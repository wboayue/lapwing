# The Quail X4's weighed-parts inertia reads 0.891 / 0.884 / 0.983 of its part-by-part sum

**Measured:** 2026-12-26, from `quail-x4-model` at a591e23 (`src/quail_x4.toml`, the printed
parts' STL meshes). **Issue:** [#995](https://github.com/wboayue/lapwing/issues/995). It's a sum,
not a measurement: a pendulum check on the built Quail is
[#994](https://github.com/wboayue/lapwing/issues/994).

**Basis:** a 34-part sum about the center of mass, 1.4726 kg in total:

- each printed part from its mesh, at its typical weight;
- the motors as cylinders;
- the props spinning (a rod of the diameter, averaged over a turn);
- the tubes as rods;
- the battery as a box;
- the bought parts as points;
- the wiring as a 120 × 120 × 60 mm box over the hub.

It gives roll 0.01754, pitch 0.01871, and yaw 0.03154 kg·m².

**Parts models**, as `parts_inertia_kgm2` takes them: four arm ends as points at the motors on
the diagonals (0.50 m), the battery (0.54 kg, 150 × 48 × 38 mm) as a box at its offset from the arms' plane
(31.0 mm below), and the rest at the center. The arm end is 0.1195 kg: motor and prop 0.078,
mount 0.0415.

| Set | Weighs | Roll, pitch, yaw (kg·m²) | Share of the sum |
|---|---|---|---|
| A | motor + prop, battery a point at the center | 0.00975, 0.00975, 0.0195 | 0.556, 0.521, 0.618 |
| B | motor + prop, battery a box at its offset | 0.01044, 0.01135, 0.02062 | 0.595, 0.607, 0.654 |
| C | arm end (motor + prop + mount), battery a point | 0.01494, 0.01494, 0.02988 | 0.852, 0.799, 0.947 |
| **D** | **arm end, battery a box at its offset** | **0.01563, 0.01653, 0.03099** | **0.891, 0.884, 0.983** |
| E | D + the hub as a 120 × 120 × 60 mm box | 0.01631, 0.01722, 0.03208 | 0.930, 0.920, 1.017 |
| F | E + the tubes as rods | 0.01684, 0.01775, 0.03318 | 0.960, 0.949, 1.052 |

**So:** set D is what `initial_gains` asks a builder to weigh
([weighing the parts](../tuning/copter-initial-gains.md#weighing-the-parts)). The model reads low because it leaves out the parts' own
extent. The `initial_gains` sim test flies every sim copter at D's shares, the low end of the
band, and at its true inertia.

**In [`airframes/quail-x4.json`](../../airframes/quail-x4.json):** set D, computed, not weighed
([#994](https://github.com/wboayue/lapwing/issues/994)):

| Part | Key | Value | Source |
|---|---|---|---|
| Arm end (motor + prop + mount) | `arm_end_mass_kg` | 0.1195 kg | computed: motor and prop 0.078, mount 0.0415 |
| Battery | `battery_mass_kg` | 0.54 kg | computed |
| Battery size | `battery_size_m` | 0.150 × 0.048 × 0.038 m | computed |
| Battery below the arms | `battery_offset_m` | 0.031 m | computed |

`initial_gains` reads them as roll 0.01563, pitch 0.01653, yaw 0.03099 kg·m², and the yaw torque
from the 10-inch prop as 0.0773 × 0.254 m = 0.0196 m. The sim `quail_x4`'s inertia (0.0283,
0.0283, 0.0566) is 1.6×, 1.5×, and 1.8× the sum, and its yaw torque (0.032 m) 1.6× the prop
fit's: both are `quadcopter_x()`'s scaled, not the Quail's.

<details><summary>The sum and the models (<code>python3 -I quail_inertia.py &lt;quail-x4-model checkout&gt;</code>)</summary>

```python
"""Quail X4 inertia: a component sum (each part with its extent) against parts models a
hobbyist can feed (#995). CAD frame mm: x right, y nose, z up. Roll about y, pitch about x."""
import sys, os, tomllib, struct
import numpy as np
root = sys.argv[1]
cfg = tomllib.load(open(os.path.join(root, "src/quail_x4.toml"), "rb"))
L, S, W, P = cfg["layout"], cfg["stand_ins"], cfg["weights"], cfg["printed"]

def stl(path):
    b = open(path, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("x", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(np.float64)

def mesh_props(tri):
    """Volume, centroid, and second moments (∫xx etc.) of a closed mesh, by signed tetrahedra."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v6 = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = v6.sum() / 6
    cen = (v6[:, None] * (a + b + c)).sum(0) / (24 * vol)
    # ∫ x_i x_j over tetra (0,a,b,c) = det/120 * (sum_k p_ki p_kj + (sum p_i)(sum p_j))
    s = a + b + c
    M = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            M[i, j] = (v6 * (a[:, i]*a[:, j] + b[:, i]*b[:, j] + c[:, i]*c[:, j] + s[:, i]*s[:, j])).sum() / 120
    return vol, cen, M

def inertia_from_second(m_kg, second_per_vol, vol):
    """Inertia tensor about the origin (kg mm²) from ∫ x x^T dV scaled to mass."""
    S2 = second_per_vol * (m_kg / vol)
    return np.trace(S2) * np.eye(3) - S2

def point(m, p):
    p = np.asarray(p, float); return m * (p @ p * np.eye(3) - np.outer(p, p))

def box(m, lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    c, d = (lo + hi) / 2, hi - lo
    own = m / 12 * np.diag([d[1]**2 + d[2]**2, d[0]**2 + d[2]**2, d[0]**2 + d[1]**2])
    return own + point(m, c)

def cyl_z(m, r, z0, z1, center):
    h = z1 - z0
    own = np.diag([m*(3*r*r + h*h)/12, m*(3*r*r + h*h)/12, m*r*r/2])
    return own + point(m, (center[0], center[1], (z0 + z1)/2))

def radial_rod(m, r0, r1, az, z):
    """A thin rod along the radial line at azimuth az from r0 to r1 (mm), at height z."""
    d = np.array([np.cos(np.radians(az)), np.sin(np.radians(az)), 0.0])
    # ∫ over the rod of p p^T: p = r d + z e_z
    rr = (r1**3 - r0**3) / (3 * (r1 - r0)); rm = (r0 + r1) / 2
    ez = np.array([0, 0, 1.0])
    S2 = m * (rr * np.outer(d, d) + rm * z * (np.outer(d, ez) + np.outer(ez, d)) + z*z*np.outer(ez, ez))
    return np.trace(S2) * np.eye(3) - S2

def spinning_prop(m, dia, center):
    """A two-blade prop as a thin rod of the diameter, averaged over its spin: mL²/24 about each in-plane axis."""
    l2 = dia**2
    own = np.diag([m*l2/24, m*l2/24, m*l2/12])
    return own + point(m, center)

R = L["motor_r"]
azs = [45, 225, 135, 315]
diag = lambda r, z, az: (r*np.cos(np.radians(az)), r*np.sin(np.radians(az)), z)
parts = {}   # name -> (kg, tensor about the CAD origin, mm)
for name, p in P.items():
    vol, cen, M = mesh_props(stl(os.path.join(root, "exports/stl", name + ".stl")))
    parts[name] = (p["kg"], inertia_from_second(p["kg"], M, vol), cen)
mz0, mz1 = S["motor_z"]
for i, az in enumerate(azs):
    x, y, _ = diag(R, 0, az)
    m = cfg["motor"]["grams"] / 1000
    parts[f"motor{i}"] = (m, cyl_z(m, S["motor_d"]/2, mz0, mz1, (x, y)), np.array([x, y, (mz0+mz1)/2]))
    parts[f"prop{i}"] = (W["prop_kg"], spinning_prop(W["prop_kg"], cfg["prop"]["diameter"]*1000, diag(R, S["prop_z"], az)), np.array(diag(R, S["prop_z"], az)))
    t0, t1 = L["tube_start"], R - L["tube_stop"]
    parts[f"tube{i}"] = (W["tube_kg"], radial_rod(W["tube_kg"], t0, t1, az, 0), np.array(diag((t0+t1)/2, 0, az)))
lo, hi = S["battery"]
mb = cfg["pack"]["grams"] / 1000
parts["battery"] = (mb, box(mb, lo, hi), (np.array(lo) + np.array(hi)) / 2)
for name, p in cfg["bought"].items():
    parts[name] = (p["kg"], point(p["kg"], p["at"]), np.array(p["at"], float))
# Wiring, screws: over the hub, a 120 x 120 x 60 box at the hub's center
hub_lo, hub_hi = (-60, -60, -25), (60, 60, 35)
parts["wiring"] = (W["wiring_kg"], box(W["wiring_kg"], hub_lo, hub_hi), np.array([0, 0, 5.0]))

total = sum(m for m, _, _ in parts.values())
cg = sum(m * c for m, _, c in parts.values()) / total
I0 = sum(I for _, I, _ in parts.values())
Icg = I0 - point(total, cg)
def ax(I):  # roll (about y), pitch (about x), yaw (about z), kg m²
    return np.array([I[1, 1], I[0, 0], I[2, 2]]) * 1e-6
truth = ax(Icg)
print(f"component sum: {total:.4f} kg, cg {cg.round(1)} mm (RF z {cg[2]+70:.1f}; toml expects {cfg['expect']['cg_mm']}), "
      f"roll/pitch/yaw {truth.round(5)}")

# Parts models: what a hobbyist weighs. Moment arm: motors at R on the diagonals, through the CG plane.
arm_m = R / 1000 * np.sqrt(0.5)
motor_prop = cfg["motor"]["grams"] / 1000 + W["prop_kg"]
mount = P["motor_mount_fr"]["kg"]
arm_end = motor_prop + mount
bat_size = (np.array(hi) - np.array(lo)) / 1000
# The tool takes the battery offset from the arms' plane (z = 0 here), not the CG.
bat_off_z = ((lo[2] + hi[2]) / 2) / 1000

def model_axes(craft, end, battery_box=True, battery_offset=True, hub=None, tubes=False):
    # roll about y: x² + z² ; pitch about x: y² + z²
    rest = craft - mb - 4 * end - (4 * W["tube_kg"] if tubes else 0)
    rp = 4 * end * arm_m**2
    roll, pitch, yaw = rp, rp, 4 * end * (R / 1000)**2
    sx, sy, sz = bat_size
    if battery_box:
        roll += mb * (sx*sx + sz*sz) / 12; pitch += mb * (sy*sy + sz*sz) / 12; yaw += mb * (sx*sx + sy*sy) / 12
    if battery_offset:
        roll += mb * bat_off_z**2; pitch += mb * bat_off_z**2
    if hub is not None:
        hx, hy, hz = hub
        roll += rest * (hx*hx + hz*hz) / 12; pitch += rest * (hy*hy + hz*hz) / 12; yaw += rest * (hx*hx + hy*hy) / 12
    if tubes:
        t0, t1 = L["tube_start"] / 1000, (R - L["tube_stop"]) / 1000
        rr = (t1**3 - t0**3) / (3 * (t1 - t0))
        roll += 4 * W["tube_kg"] * rr * 0.5; pitch += 4 * W["tube_kg"] * rr * 0.5; yaw += 4 * W["tube_kg"] * rr
    return np.array([roll, pitch, yaw])

rows = [
    ("A: motor+prop, battery point at center", dict(end=motor_prop, battery_box=False, battery_offset=False)),
    ("B: motor+prop, battery box + offset", dict(end=motor_prop)),
    ("C: arm end (motor+prop+mount), battery point", dict(end=arm_end, battery_box=False, battery_offset=False)),
    ("D: arm end, battery box + offset", dict(end=arm_end)),
    ("E: arm end, battery box + offset, hub 120x120x60", dict(end=arm_end, hub=(0.12, 0.12, 0.06))),
    ("F: E + tubes as rods", dict(end=arm_end, hub=(0.12, 0.12, 0.06), tubes=True)),
]
print(f"arm end {arm_end:.4f} kg (motor+prop {motor_prop:.3f}, mount {mount}); battery offset {bat_off_z*1000:.1f} mm from the arms' plane")
for label, kw in rows:
    I = model_axes(total, **kw)
    print(f"{label:50s} {I.round(5)}  share {(I / truth).round(4)}")
```

Output:

```
component sum: 1.4726 kg, cg [-0.  -1.4  3.9] mm (RF z 73.9; toml expects [0.0, -1.4, 72.6]), roll/pitch/yaw [0.01754 0.01871 0.03154]
arm end 0.1195 kg (motor+prop 0.078, mount 0.0415); battery offset -31.0 mm from the arms' plane
A: motor+prop, battery point at center             [0.00975 0.00975 0.0195 ]  share [0.5559 0.5212 0.6183]
B: motor+prop, battery box + offset                [0.01044 0.01135 0.02062]  share [0.5951 0.6066 0.6537]
C: arm end (motor+prop+mount), battery point       [0.01494 0.01494 0.02988]  share [0.8517 0.7985 0.9472]
D: arm end, battery box + offset                   [0.01563 0.01653 0.03099]  share [0.8909 0.8839 0.9826]
E: arm end, battery box + offset, hub 120x120x60   [0.01631 0.01722 0.03208]  share [0.9298 0.9203 1.0172]
F: E + tubes as rods                               [0.01684 0.01775 0.03318]  share [0.9601 0.9487 1.0519]
```
</details>
