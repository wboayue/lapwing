# FusionNav sheds a tilt error in hover about as fast as PX4's EKF2 and ArduPilot's EKF3

Measured 2026-12-27 on `lapwing-sim` and with a model of each filter
([#1016](https://github.com/wboayue/lapwing/issues/1016)).

## What was measured

In hover the accelerometer reads the thrust along body z whatever the lean, so it can't show a
tilt error. Each filter learns the error from the sideways velocity it drifts off the GNSS
receiver's. PX4's EKF2 fuses the accelerometer as gravity only with no horizontal aiding
(`Ekf::controlGravityFusion`, `EKF2_IMU_CTRL` bit 2).

**On the sim.** `sheds_a_tilt_error_in_hover_as_fast_as_ekf2` (`crates/lapwing-sim/tests/estimation.rs`):

- QuadCopterX's configs on `FusionNav` of synthesized sensors, as the board flies under HIL.
- It hovers 10 s armed, then the gyro reads `knock / 0.1 s` too much for 0.1 s.
- The time is from the knock's end to the first tick under 1° of roll and pitch error.
- Each cell is the median of 7 seeds, in s.

| Knock | Gyro noise, rad/s | Right roll | Left roll | Nose-up pitch | Nose-down pitch |
|---|---|---|---|---|---|
| 5° | 0.01 | 4.10 | 6.10 | 5.90 | 4.30 |
| 5° | 0.03 | 4.10 | 5.84 | 5.50 | 4.30 |
| 8° | 0.01 | 5.10 | 6.90 | 6.90 | 5.50 |
| 8° | 0.03 | 5.04 | 6.50 | 6.30 | 5.30 |

The hover carries a standing estimate error, about −0.35° of roll and +0.3° of pitch. A knock
that adds to it (left roll, nose-up pitch) lands larger and takes longer.

**The model.** It runs one tilt axis at a time, with three states: position, velocity, and tilt
(`v' = g · tilt`).

- The covariance converges for 600 s with GNSS velocity and position fused every 0.2 s. Then the
  mean error, from a 5° or 8° tilt, is propagated until it stays under 1°.
- An accelerometer-bias state changes no time.
- The script is below. It needs numpy; run it with `python3 tilt_recovery_model.py`.

| Filter | Process noise (per its parameters) | GNSS noise | 5° → 1°, s | 8° → 1°, s |
|---|---|---|---|---|
| PX4 EKF2 (`Ekf::predictCovariance`, `updateGnssVel`, `updateGnssPos`) | `EKF2_GYR_NOISE` 0.015 rad/s, `EKF2_ACC_NOISE` 0.35 m/s², each a σ per `EKF2_PREDICT_US` 10 ms step | `EKF2_GPS_V_NOISE` 0.3 m/s, `EKF2_GPS_P_NOISE` 0.5 m | **6.8** | **7.6** |
| ArduPilot EKF3 (`NavEKF3_core::CovariancePrediction`, `FuseVelPosNED`) | `EK3_GYRO_P_NSE` 0.015, `EK3_ACC_P_NSE` 0.35, per `EKF_TARGET_DT` 12 ms step | `EK3_VELNE_M_NSE` 0.3, `EK3_POSNE_M_NSE` 0.5 | 6.6 | 7.4 |
| ArduPilot `AP_AHRS_DCM::drift_correction` (first order) | `AHRS_RP_P` 0.2: τ 5 s | — | 8.0 | 10.4 |
| `FusionNav` (fusion-nav 0.1.0 as lapwing configures it) | `gyro_white` 0.015, `accel_white` 0.35, as densities | 0.3 m/s at 0.5 s correlation, 1.7 m at 50 s | 4.6 | 5.8 |

Read from PX4 at c4e4ef98e9 and ArduPilot at 368dc0c428.

**Sensitivity.** Each line changes one input from the rows above.

| Change | 5° → 1°, s | 8° → 1°, s |
|---|---|---|
| EKF2 with a receiver's 1.7 m position accuracy | 7.2 | 8.4 |
| EKF2 with an accelerometer-bias state (0.2 m/s² start, 0.003 walk) | 6.8 | 7.6 |
| `FusionNav`, `accel_white` ×0.5 | 3.6 | 4.2 |
| `FusionNav`, `gyro_white` ×1.5 | 3.4 | 4.2 |
| `FusionNav`, `gyro_white` ×2 | 2.8 | 3.4 |
| `FusionNav`, GNSS velocity fused uncorrelated | 4.2 | 5.4 |

## What follows

- **The model reads `FusionNav` faster than the sim flies it.**
  - Against the mean over the four directions (5.10 s and 6.10 s at 0.01 rad/s): 10% and 5% faster.
  - Against the slowest direction (6.10 s and 6.90 s): 25% and 16% faster.
  - So the sim test holds every direction's median to EKF2's modeled times as they stand, not tightened.
- **The model propagates the mean error**, so it is compared with a median over seeds, not the
  worst seed. On the sweep's 20 seeds the worst run at gyro noise 0.03 took 9.7 s.
- **A faster filter is cheap to build and costly to fly.**
  - Halving `accel_white` sheds the error 0.8–1.6 s sooner on the sim.
  - But replaying fusion-nav's real logs on lapwing's correlations, a vibrating airframe's tilt
    peaked at 4.2° against 2.7°, and another log's GNSS rejections doubled (795 against 392).
    The sim's accelerometer has no vibration, so it can't show this.

## The model

```python
"""Per-axis steady-state Kalman recovery from a tilt error in hover, from each estimator's
default noise parameters. States: position, velocity, tilt (rad), [accel bias]. v' = g*tilt (+ba).
GNSS velocity and position fused every 0.2 s. Returns time for the mean tilt error to stay under 1 deg."""
import numpy as np, math
G = 9.80665

def run(name, q_tilt, q_vel, r_vel, r_pos, dt=0.01, gnss_dt=0.2, vel_infl=1.0, pos_infl=1.0,
        bias=None, lag=0.0):
    n = 4 if bias else 3
    F = np.eye(n); F[0,1] = dt; F[1,2] = G*dt
    Q = np.zeros((n,n)); Q[1,1] = q_vel*dt; Q[2,2] = q_tilt*dt
    if bias:
        F[1,3] = dt; Q[3,3] = bias[1]*dt
    P = np.diag([1.0, 1.0, math.radians(3)**2] + ([bias[0]**2] if bias else []))
    Hv = np.zeros((1,n)); Hv[0,1] = 1; Hp = np.zeros((1,n)); Hp[0,0] = 1
    steps = int(round(gnss_dt/dt))
    def fuse(P, e, H, r_gain):
        S = (H@P@H.T)[0,0] + r_gain
        K = (P@H.T)/S
        I_KH = np.eye(n) - K@H
        return I_KH@P@I_KH.T + K*r_gain@K.T, (I_KH@e if e is not None else None)
    e = None
    out = {}
    for start in (5.0, 8.0):
        # converge P
        Pc = P.copy()
        for k in range(int(600/dt)):
            Pc = F@Pc@F.T + Q
            if k % steps == 0:
                Pc,_ = fuse(Pc, None, Hv, r_vel*vel_infl)
                Pc,_ = fuse(Pc, None, Hp, r_pos*pos_infl)
        e = np.zeros((n,1)); e[2,0] = math.radians(start)
        t_under = None; last_over = 0.0
        for k in range(int(120/dt)):
            e = F@e; Pc = F@Pc@F.T + Q
            if k % steps == 0:
                Pc,e = fuse(Pc, e, Hv, r_vel*vel_infl)
                Pc,e = fuse(Pc, e, Hp, r_pos*pos_infl)
            if abs(math.degrees(e[2,0])) >= 1.0: last_over = (k+1)*dt
        out[start] = last_over
        sig = math.degrees(math.sqrt(Pc[2,2]))
    print(f"{name:58s} 5deg->1: {out[5.0]:5.1f} s   8deg->1: {out[8.0]:5.1f} s   tilt sigma {sig:.2f} deg")
    return out

# PX4 EKF2 (c4e4ef98e9): EKF2_GYR_NOISE 0.015 rad/s, EKF2_ACC_NOISE 0.35 m/s2, added per step as (sigma*dt)^2
# at EKF2_PREDICT_US 10 ms -> rate sigma^2*dt; EKF2_GPS_V_NOISE 0.3, EKF2_GPS_P_NOISE 0.5
dt=0.01
run("PX4 EKF2 defaults (vel 0.3, pos 0.5)", 0.015**2*dt, 0.35**2*dt, 0.3**2, 0.5**2)
run("PX4 EKF2, receiver pos accuracy 1.7 m", 0.015**2*dt, 0.35**2*dt, 0.3**2, 1.7**2)
run("PX4 EKF2 + accel bias (0.2 init, 0.003 walk)", 0.015**2*dt, 0.35**2*dt, 0.3**2, 0.5**2, bias=(0.2,(0.003)**2*dt))
# ArduPilot EKF3 (368dc0c428): EK3_GYRO_P_NSE 0.015, EK3_ACC_P_NSE 0.35 at EKF_TARGET_DT 12 ms; EK3_VELNE_M_NSE 0.3 (copter), EK3_POSNE_M_NSE 0.5
d3=0.012
run("ArduPilot EKF3 copter defaults", 0.015**2*d3, 0.35**2*d3, 0.3**2, 0.5**2)
# fusion-nav 0.1.0 as lapwing configures it: densities 1.5e-2, 3.5e-1; vel 0.3 with tau 0.5 s (x5.06); pos 1.7 with tau 50 s (x500)
vi = (1+math.exp(-0.2/0.5))/(1-math.exp(-0.2/0.5)); pi_ = (1+math.exp(-0.2/50))/(1-math.exp(-0.2/50))
run("lapwing main (fusion-nav defaults)", 0.015**2, 0.35**2, 0.3**2, 1.7**2, vel_infl=vi, pos_infl=pi_)
run("lapwing main + accel bias state", 0.015**2, 0.35**2, 0.3**2, 1.7**2, vel_infl=vi, pos_infl=pi_, bias=(0.05,(2.2e-3)**2))
for m in (2,3,5): run(f"lapwing gyro_white x{m}", (0.015*m)**2, 0.35**2, 0.3**2, 1.7**2, vel_infl=vi, pos_infl=pi_)
run("lapwing vel white (no correlation)", 0.015**2, 0.35**2, 0.3**2, 1.7**2, vel_infl=1, pos_infl=pi_)
run("lapwing vel floor 0.12", 0.015**2, 0.35**2, 0.12**2, 1.7**2, vel_infl=vi, pos_infl=pi_)
# first-order references
import math as m
for name,kp in (("ArduPilot AP_AHRS_DCM AHRS_RP_P 0.2 (tau 5 s)",0.2),):
    print(f"{name:58s} 5deg->1: {m.log(5)/kp:5.1f} s   8deg->1: {m.log(8)/kp:5.1f} s")
run("lapwing accel_white x0.5", 0.015**2, 0.175**2, 0.3**2, 1.7**2, vel_infl=vi, pos_infl=pi_)
run("lapwing gyro x1.5", 0.0225**2, 0.35**2, 0.3**2, 1.7**2, vel_infl=vi, pos_infl=pi_)
```
