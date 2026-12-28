//! A multirotor resting on points of its frame: see [`ContactPoints`].

use lapwing::nalgebra::UnitQuaternion;
use lapwing::{GRAVITY, Vec3};

use crate::body::{Body, MassProperties};
use crate::model::{ModelError, check_non_negative, check_positive};

#[cfg(test)]
mod tests;

/// Most contact points a [`ContactPoints`] holds: a box's eight corners.
pub const MAX_CONTACT_POINTS: usize = 8;

/// Fewest contact points that hold a body up: three span a plane.
const MIN_CONTACT_POINTS: usize = 3;

/// Sliding speed below which friction falls linearly to zero, in m/s. It stands in for a
/// static friction the body's state can't hold (no stick anchor per point): a body at rest on
/// a slope creeps downhill at `SLIP_MPS · tan(slope) / friction`, 0.17 mm/s at 0.5° on a
/// friction of 0.5.
const SLIP_MPS: f32 = 0.01;

/// The points of a multirotor's frame that touch the ground: a box's bottom corners, or the tips
/// of its legs.
///
/// Each point the ground meets pushes back as a spring and a damper: harder the deeper it sinks
/// and the faster it sinks, never pulling. A point sliding over the ground meets Coulomb
/// friction, the model's [`ground_friction`](crate::MultirotorModel::ground_friction) times its
/// push. With these a copter rests unevenly, rests on a slope, pivots on one point, tips over
/// an edge, and lies on its back, where the level rest (no contact points) holds it level and
/// still.
///
/// A convex frame's lowest point over a plane is always a vertex, so a box's eight corners
/// cover every attitude: its bottom four at rest, its top four on its back.
///
/// # Examples
///
/// ```
/// use lapwing::Vec3;
/// use lapwing_sim::ContactPoints;
///
/// // Four leg tips 0.2 m out and 0.1 m below the center of mass, plus the frame's top.
/// let legs = ContactPoints::new(
///     &[
///         Vec3::new(0.2, 0.0, 0.1),
///         Vec3::new(0.0, 0.2, 0.1),
///         Vec3::new(-0.2, 0.0, 0.1),
///         Vec3::new(0.0, -0.2, 0.1),
///         Vec3::new(0.0, 0.0, -0.05),
///     ],
///     3000.0,
///     60.0,
/// )
/// .expect("3 to 8 points");
/// assert_eq!(legs.points_m().len(), 5);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoints {
    /// FRD body offsets from the center of mass, in m; the first `count` are used.
    points_m: [Vec3; MAX_CONTACT_POINTS],
    count: usize,
    /// Each point's push per meter it sinks into the ground, in N/m. Higher: a shallower sink
    /// at rest, and a shorter integration step to stay stable
    /// ([`MultirotorModel::validate`](crate::MultirotorModel::validate)).
    pub stiffness_n_per_m: f32,
    /// Each point's push per m/s it sinks, in N·s/m: it damps the bounce on the springs.
    pub damping_n_per_mps: f32,
}

impl ContactPoints {
    /// Contact at `points_m` (FRD body offsets from the center of mass, in m), each with
    /// `stiffness_n_per_m` and `damping_n_per_mps`.
    ///
    /// # Errors
    ///
    /// [`ModelError::ContactPointCount`] for fewer than 3 or more than [`MAX_CONTACT_POINTS`]
    /// points. Their values are checked by [`MultirotorModel::validate`](crate::MultirotorModel::validate).
    pub fn new(
        points_m: &[Vec3],
        stiffness_n_per_m: f32,
        damping_n_per_mps: f32,
    ) -> Result<Self, ModelError> {
        if !(MIN_CONTACT_POINTS..=MAX_CONTACT_POINTS).contains(&points_m.len()) {
            return Err(ModelError::ContactPointCount(points_m.len()));
        }
        let mut stored = [Vec3::zeros(); MAX_CONTACT_POINTS];
        stored[..points_m.len()].copy_from_slice(points_m);
        Ok(ContactPoints {
            points_m: stored,
            count: points_m.len(),
            stiffness_n_per_m,
            damping_n_per_mps,
        })
    }

    /// The eight corners of a box `length_m` long (body x), `width_m` wide (body y), and
    /// `height_m` tall, centered over the center of mass with its bottom `bottom_below_cg_m`
    /// below it (FRD: +z down). In order: the bottom's front-left, front-right, rear-left, and
    /// rear-right corners, then the top's in the same order.
    ///
    /// # Examples
    ///
    /// ```
    /// use lapwing_sim::ContactPoints;
    ///
    /// let points = ContactPoints::box_corners(0.31, 0.31, 0.10, 0.0726, 3000.0, 60.0);
    /// assert_eq!(points.points_m().len(), 8);
    /// ```
    pub fn box_corners(
        length_m: f32,
        width_m: f32,
        height_m: f32,
        bottom_below_cg_m: f32,
        stiffness_n_per_m: f32,
        damping_n_per_mps: f32,
    ) -> Self {
        let (front_m, right_m) = (length_m / 2.0, width_m / 2.0);
        let (bottom_m, top_m) = (bottom_below_cg_m, bottom_below_cg_m - height_m);
        let mut points_m = [Vec3::zeros(); MAX_CONTACT_POINTS];
        let corners = [
            (front_m, -right_m),
            (front_m, right_m),
            (-front_m, -right_m),
            (-front_m, right_m),
        ];
        for (index, (x_m, y_m)) in corners.into_iter().enumerate() {
            points_m[index] = Vec3::new(x_m, y_m, bottom_m);
            points_m[index + 4] = Vec3::new(x_m, y_m, top_m);
        }
        ContactPoints {
            points_m,
            count: MAX_CONTACT_POINTS,
            stiffness_n_per_m,
            damping_n_per_mps,
        }
    }

    /// The points, FRD body offsets from the center of mass, in m.
    pub fn points_m(&self) -> &[Vec3] {
        &self.points_m[..self.count]
    }

    /// Checks the points are finite, the stiffness positive and the damping non-negative, and
    /// that the explicit integration step `max_step_s` stays stable on them.
    ///
    /// A point's spring and damper act on an effective mass `1 / (1/m + r²/I)`, `r` the farthest
    /// point and `I` the least inertia: the mass felt at that point, translation and turn
    /// together. The semi-implicit Euler step stays stable while the spring's `ω·h` is under 2
    /// and the damper's `c·h / mass` under 2. All `n` points may touch together (eight on a flat
    /// ring), adding their springs and dampers, so each is held to its share of those, at most a
    /// quarter: `k·h² / mass ≤ 4 / max(n, 4)` and `c·h / mass ≤ 2 / max(n, 4)`, with margin
    /// against the bound of 2 for the springs alone.
    pub(crate) fn validate(
        &self,
        mass: &MassProperties,
        max_step_s: f32,
    ) -> Result<(), ModelError> {
        if self
            .points_m()
            .iter()
            .any(|point_m| !point_m.iter().all(|v| v.is_finite()))
        {
            return Err(ModelError::NotFinite("ground_contact.points_m"));
        }
        check_positive(&[("ground_contact.stiffness_n_per_m", self.stiffness_n_per_m)])?;
        check_non_negative(&[("ground_contact.damping_n_per_mps", self.damping_n_per_mps)])?;
        let farthest_m = self
            .points_m()
            .iter()
            .map(|point_m| point_m.norm())
            .fold(0.0, f32::max);
        let least_inertia_kgm2 = mass.inertia_kgm2.min();
        let per_effective_kg = 1.0 / mass.mass_kg + farthest_m * farthest_m / least_inertia_kgm2;
        let touching = self.count.max(4) as f32;
        let spring = self.stiffness_n_per_m * max_step_s * max_step_s * per_effective_kg;
        let damper = self.damping_n_per_mps * max_step_s * per_effective_kg;
        if spring > 4.0 / touching || damper > 2.0 / touching {
            return Err(ModelError::ContactTooStiff);
        }
        Ok(())
    }

    /// How far the center of mass sits from the ground, along its normal `into_ground_ned`,
    /// resting on these points at `attitude`: the lowest point's depth below the center of mass,
    /// less the springs' sink under the weight `mass_kg` shared by the points within 1 mm of it.
    pub(crate) fn rest_height_m(
        &self,
        mass_kg: f32,
        attitude: &UnitQuaternion<f32>,
        into_ground_ned: &Vec3,
    ) -> f32 {
        let depth_m = |point_m: &Vec3| (attitude * point_m).dot(into_ground_ned);
        let lowest_m = self
            .points_m()
            .iter()
            .map(depth_m)
            .fold(f32::NEG_INFINITY, f32::max);
        let carrying = self
            .points_m()
            .iter()
            .filter(|point_m| depth_m(point_m) > lowest_m - REST_SHARE_BAND_M)
            .count();
        let sink_m = mass_kg * GRAVITY / (carrying as f32 * self.stiffness_n_per_m);
        lowest_m - sink_m
    }
}

/// Points this close to the lowest share the weight at rest, in m.
const REST_SHARE_BAND_M: f32 = 0.001;

/// One contact point held as a hinge: see [`SimCopter::with_pinned_contact_point`](crate::SimCopter::with_pinned_contact_point).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Pin {
    /// Which of the [`ContactPoints`] is held.
    pub index: usize,
    /// The weight, in N: the hold's clock starts the first step the thrust's upward part passes
    /// it.
    pub weight_n: f32,
    /// How long the hold lasts once the thrust passes the weight, in s.
    pub hold_s: f32,
    /// Time since the thrust passed the weight, in s; `None` before.
    pub lifting_s: Option<f32>,
    /// Where the point is held (NED, m): its position the first step it touches the ground.
    pub anchor_ned_m: Option<Vec3>,
}

impl Pin {
    /// A hold on point `index` lasting `hold_s` once the thrust passes `weight_n`.
    pub(crate) fn new(index: usize, weight_n: f32, hold_s: f32) -> Self {
        Pin {
            index,
            weight_n,
            hold_s,
            lifting_s: None,
            anchor_ned_m: None,
        }
    }

    /// Advances the hold's clock a step of `h` s under `lift_n` of upward thrust; whether it
    /// still holds after.
    fn holds(&mut self, lift_n: f32, h: f32) -> bool {
        self.lifting_s = match self.lifting_s {
            Some(lifting_s) => Some(lifting_s + h),
            None if lift_n > self.weight_n => Some(0.0),
            None => None,
        };
        self.lifting_s
            .is_none_or(|lifting_s| lifting_s < self.hold_s)
    }
}

/// The ground under a body on [`ContactPoints`]: a plane through the origin, the points'
/// friction on it, and an optional [`Pin`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Contact {
    pub points: ContactPoints,
    /// Coulomb friction coefficient against the ground.
    pub friction: f32,
    /// Unit vector into the ground (NED): `(0, 0, 1)` on level ground.
    pub into_ground_ned: Vec3,
    pub pin: Option<Pin>,
}

/// The ground's push on a body over one step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Wrench {
    /// Force (north, east, down), in N.
    pub force_ned_n: Vec3,
    /// Torque on the FRD body axes about the center of mass, in N·m.
    pub torque_nm: Vec3,
    /// Whether any point touches the ground (or is pinned).
    pub touching: bool,
}

impl Contact {
    /// The ground's force and torque on `body` from the state before the step of `h` s, and
    /// whether any point touches. `lift_n` is the thrust's upward part, in N, which starts the
    /// pin's clock: at its end the pin lets go for good.
    pub(crate) fn wrench(&mut self, body: &Body, lift_n: f32, h: f32) -> Wrench {
        if self.pin.as_mut().is_some_and(|pin| !pin.holds(lift_n, h)) {
            self.pin = None;
        }
        let mut wrench = Wrench {
            force_ned_n: Vec3::zeros(),
            torque_nm: Vec3::zeros(),
            touching: false,
        };
        let points = self.points;
        for (index, point_m) in points.points_m().iter().enumerate() {
            let position_ned_m = body.position_ned_m + body.attitude * point_m;
            let force_ned_n = match self.anchor_ned_m(index, position_ned_m) {
                Some(anchor_ned_m) => {
                    self.held_force_ned_n(body, point_m, position_ned_m - anchor_ned_m)
                }
                None => match self.push_ned_n(body, point_m, position_ned_m) {
                    Some(force_ned_n) => force_ned_n,
                    None => continue,
                },
            };
            wrench.touching = true;
            wrench.force_ned_n += force_ned_n;
            let force_body_n = body.attitude.inverse_transform_vector(&force_ned_n);
            wrench.torque_nm += point_m.cross(&force_body_n);
        }
        wrench
    }

    /// Where point `index`, at `position_ned_m`, is held, if the pin holds it: from the first
    /// step it touches the ground, so a point pinned in the air falls free until it lands.
    fn anchor_ned_m(&mut self, index: usize, position_ned_m: Vec3) -> Option<Vec3> {
        let into_ground = self.into_ground_ned;
        let pin = self.pin.as_mut().filter(|pin| pin.index == index)?;
        if pin.anchor_ned_m.is_none() && position_ned_m.dot(&into_ground) > 0.0 {
            pin.anchor_ned_m = Some(position_ned_m);
        }
        pin.anchor_ned_m
    }

    /// A free point's push (NED, N), or `None` above the ground: the spring and damper along the
    /// ground's normal, never pulling, and friction against its sliding.
    fn push_ned_n(&self, body: &Body, point_m: &Vec3, position_ned_m: Vec3) -> Option<Vec3> {
        let into_ground = self.into_ground_ned;
        // Positive below the ground.
        let depth_m = position_ned_m.dot(&into_ground);
        if depth_m <= 0.0 {
            return None;
        }
        let velocity_ned_mps = point_velocity_ned_mps(body, point_m);
        let sink_mps = velocity_ned_mps.dot(&into_ground);
        let spring_n = self.points.stiffness_n_per_m * depth_m;
        let damper_n = self.points.damping_n_per_mps * sink_mps;
        // Never pulls: a point rising out fast feels no grip.
        let normal_n = (spring_n + damper_n).max(0.0);
        let slide_ned_mps = velocity_ned_mps - into_ground * sink_mps;
        let slide_mps = slide_ned_mps.norm();
        let friction_ned_n = if slide_mps > 0.0 {
            // Coulomb above SLIP_MPS, falling linearly to zero below it.
            -slide_ned_mps * (self.friction * normal_n / slide_mps.max(SLIP_MPS))
        } else {
            Vec3::zeros()
        };
        Some(-into_ground * normal_n + friction_ned_n)
    }

    /// A pinned point's hold (NED, N): its spring and damper along the normal as a free point's,
    /// but pulling too, and the same spring and damper along the ground holding it at the anchor
    /// (`offset_ned_m` from it) where friction would let it slide.
    fn held_force_ned_n(&self, body: &Body, point_m: &Vec3, offset_ned_m: Vec3) -> Vec3 {
        let into_ground = self.into_ground_ned;
        let velocity_ned_mps = point_velocity_ned_mps(body, point_m);
        let depth_m = (body.position_ned_m + body.attitude * point_m).dot(&into_ground);
        let sink_mps = velocity_ned_mps.dot(&into_ground);
        let normal_n =
            self.points.stiffness_n_per_m * depth_m + self.points.damping_n_per_mps * sink_mps;
        let along_ground_m = offset_ned_m - into_ground * offset_ned_m.dot(&into_ground);
        let slide_ned_mps = velocity_ned_mps - into_ground * sink_mps;
        let hold_ned_n = -(along_ground_m * self.points.stiffness_n_per_m
            + slide_ned_mps * self.points.damping_n_per_mps);
        -into_ground * normal_n + hold_ned_n
    }
}

/// `point_m`'s velocity (NED, m/s): the body's plus its turn about the center of mass.
fn point_velocity_ned_mps(body: &Body, point_m: &Vec3) -> Vec3 {
    body.velocity_ned_mps + body.attitude * body.angular_velocity_radps.cross(point_m)
}
