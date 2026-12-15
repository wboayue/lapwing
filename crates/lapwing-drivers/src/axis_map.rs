//! How a sensor is mounted on the board: which of its axes points forward, right, and down.

use lapwing::Vec3;

#[cfg(test)]
mod tests;

/// One of a sensor's own axes, pointing either way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignedAxis {
    /// The sensor's +X.
    PosX,
    /// The sensor's −X.
    NegX,
    /// The sensor's +Y.
    PosY,
    /// The sensor's −Y.
    NegY,
    /// The sensor's +Z.
    PosZ,
    /// The sensor's −Z.
    NegZ,
}

impl SignedAxis {
    /// The sensor axis's index (X 0, Y 1, Z 2).
    const fn index(self) -> usize {
        match self {
            Self::PosX | Self::NegX => 0,
            Self::PosY | Self::NegY => 1,
            Self::PosZ | Self::NegZ => 2,
        }
    }

    /// +1 along the axis, −1 against it.
    const fn sign(self) -> i8 {
        match self {
            Self::PosX | Self::PosY | Self::PosZ => 1,
            Self::NegX | Self::NegY | Self::NegZ => -1,
        }
    }

    /// The reading along this axis.
    fn of(self, sensor: &Vec3) -> f32 {
        match self {
            Self::PosX => sensor.x,
            Self::NegX => -sensor.x,
            Self::PosY => sensor.y,
            Self::NegY => -sensor.y,
            Self::PosZ => sensor.z,
            Self::NegZ => -sensor.z,
        }
    }
}

/// A sensor's mounting as the sensor axis that points along each body axis: forward, right,
/// and down (FRD, the [`SensorFrame`](lapwing::estimation::SensorFrame) frame).
///
/// Covers any mounting square to the board (multiples of 90° about each axis), which is how
/// boards place their sensors. It's a rotation, so a mirror image is refused: a sensor's axes
/// are right-handed, and so is FRD.
///
/// ```
/// use lapwing::Vec3;
/// use lapwing_drivers::{AxisMap, SignedAxis};
///
/// // A sensor with +X right, +Y forward, +Z up.
/// const MOUNT: AxisMap = AxisMap::new(SignedAxis::PosY, SignedAxis::PosX, SignedAxis::NegZ);
/// let sensor = Vec3::new(1.0, 2.0, 3.0);
/// assert_eq!(MOUNT.to_body(&sensor), Vec3::new(2.0, 1.0, -3.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AxisMap {
    forward: SignedAxis,
    right: SignedAxis,
    down: SignedAxis,
}

impl AxisMap {
    /// A sensor whose axes are already forward, right, and down.
    pub const IDENTITY: Self = Self::new(SignedAxis::PosX, SignedAxis::PosY, SignedAxis::PosZ);

    /// The sensor axes that point forward, right, and down.
    ///
    /// # Panics
    ///
    /// If a sensor axis appears twice, or the three make a mirror image rather than a
    /// rotation. In a `const`, that fails the build.
    pub const fn new(forward: SignedAxis, right: SignedAxis, down: SignedAxis) -> Self {
        let (f, r, d) = (forward.index(), right.index(), down.index());
        assert!(
            f != r && r != d && f != d,
            "each sensor axis must appear once"
        );
        // The determinant of a signed permutation: the permutation's parity times the signs.
        // An even permutation (X, Y, Z in cyclic order) keeps handedness.
        let is_cyclic = (f + 1) % 3 == r;
        let parity = if is_cyclic { 1 } else { -1 };
        let determinant = parity * forward.sign() * right.sign() * down.sign();
        assert!(
            determinant == 1,
            "an axis map must be a rotation, not a mirror image"
        );
        Self {
            forward,
            right,
            down,
        }
    }

    /// A vector in the sensor's axes, in the body frame (forward, right, down).
    pub fn to_body(&self, sensor: &Vec3) -> Vec3 {
        Vec3::new(
            self.forward.of(sensor),
            self.right.of(sensor),
            self.down.of(sensor),
        )
    }
}
