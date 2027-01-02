# Findings

Measured facts about the simulators, the boards, and flight behavior that shape how runs are flown
and read.
Each finding is one file: what was measured, where, the result, and what follows from it, with
the issue holding the data. The rules they back live in the
[flight-check skill](../../.claude/skills/flight-check/SKILL.md) and `AGENTS.md`; tuned values
cite their evidence in code. RealFlight's tick rate is measured in the sitl-realflight README's
[**Timing**](../../crates/lapwing-sitl-realflight/README.md#timing).

A finding states what was measured, not what the code does now: when a simulator update or a
change makes one wrong, re-measure and update it, or delete it.

| Finding | Measured | Issue |
|---|---|---|
| [A low tick rate slows every `dt` clock](low-tick-rate-slows-clocks.md) | 2026-10-15 | #405 |
| [Back-transition handover varies run to run](back-transition-handover-varies.md) | 2026-10-15 | #404 |
| [Heading in the wind decides the eXplora's roll cycle](heading-decides-roll-cycle.md) | 2026-10-21 | #476 |
| [RealFlight wind: direction, speed, sign](realflight-wind.md) | 2026-10-20–21 | #473, #476 |
| [The eXplora's elevon trim falls with airspeed as V^-0.74](explora-trim-vs-airspeed.md) | 2026-11-01 | #648 |
| [The eXplora's hover descent swings on a soft pitch tune, not from a vortex ring](explora-descent-swing.md) | 2026-11-03 | #647 |
| [The eXplora's autotuned hover descends at 2 m/s as cleanly as at 1.5; at 2.5 its arrival lags](explora-descent-limit.md) | 2026-11-03 | #653 |
| [The eXplora's hover needs thrust 0.79–0.94 by condition and cruises at 0.86; its prop loses thrust faster at part throttle](explora-thrust.md) | 2026-11-03 | #651 |
| [The eXplora's wash pitches it nose down, harder past the stall nose first](explora-wash-pitch.md) | 2026-11-05 | #399, #661 |
| [A host stall skews an estimator flown on synthesized sensors](stalls-skew-synthesized-imu.md) | 2026-12-05 | #729, #725 |
| [RealFlight reports false body rates on the ground](realflight-ground-rates.md) | 2026-12-05 | #728, #79 |
| [RealFlight's vertical acceleration on the ground jumps past 10% of 1 g](realflight-ground-acceleration.md) | 2026-12-06 | #728, #736 |
| [The QuadCopterX's thrust goes as motor command^1.85](quadcopterx-thrust.md) | 2026-12-07 | #360 |
| [The Titan Cobra rolls into its sideways drift late in a hover angle step](titan-cobra-hover-roll-in.md) | 2026-12-07 | #569 |
| [X-Plane's simulator clock runs ahead of the wall clock](xplane-sim-clock-runs-fast.md) | 2026-12-08 | #701 |
| [X-Plane's local frame is flat: its height parts from elevation by d²/2R](xplane-local-frame-is-flat.md) | 2026-12-08 | #701 |
| [The ARK FPV's ROM DFU leave never runs the firmware; the watchdog does](ark-fpv-dfu.md) | 2026-12-11 | #840 |
| [The ARK FPV erases bank 2 without stalling the loop, and survives reading an ECC-failed word](ark-fpv-flash-store.md) | 2026-12-19 | #148 |
| [The eXplora's drag along the span rises from 0.14/s at 1 m/s to 0.26/s at 3 m/s](explora-span-drag.md) | 2026-12-09 | #616 |
| [X-Plane steps a long frame further than it took](xplane-long-frames-step-ahead.md) | 2026-12-08 | #789 |
| [X-Plane's Alia 250 moves in pitch in calm air; level at 50 m/s, its pusher, pitch, and frame timing don't drive it](xplane-alia-calm-air-pitch-motion.md) | 2026-12-08 | #582 |
| [RealFlight's physics follows the wall clock, whatever the exchange rate](realflight-physics-follows-the-wall.md) | 2026-12-14 | #874 |
| [The QuadCopterX is righted by its own fall: drag acts 5.2 cm above its center of mass](quadcopterx-fall-rights.md) | 2026-12-19 | #892 |
| [On macOS, closing a USB-CDC port's last descriptor after the device rebooted can block for minutes](macos-usb-cdc-close-after-reboot.md) | 2026-12-19 | #905 |
| [The ARK FPV's microSD card falls behind single-block FAT writes for minutes, but takes 16 KB multi-block writes at 200 KB/s](ark-fpv-sd-card.md) | 2026-12-20 | #408 |
| [FusionNav sheds a tilt error in hover about as fast as PX4's EKF2 and ArduPilot's EKF3](fusion-nav-tilt-recovery.md) | 2026-12-27 | #1016 |
| [The ARK FPV fits a noisy autotune window in 26 s on soft doubles, 1.8 s with the FPU](ark-fpv-autotune-timing.md) | 2026-12-25 | #306 |
| [The eXplora's and the Titan Cobra's thrust go as motor command^1.8](vtol-thrust-curves.md) | 2026-12-22 | #759 |
| [Quail X4's thrust goes as motor command^1.50](quail-x4-thrust.md) | 2026-12-24 | #956 |
| [Quail X4's rate loop rings at 10 Hz in fast turns on much rate D or P; D 0.06 halves it, and less D wobbles at 2–7 Hz](quail-x4-rate-ringing.md) | 2026-12-25, 2026-12-28 | #979 |
| [The eXplora's hover pitch cycles at 2.5 Hz when the drag feedforward leans on the wind estimate](explora-hover-pitch-cycle.md) | 2026-12-22–23 | #949 |
| [The eXplora's hover moves along its belly with its pitch acceleration; its belly drag acts on the whole belly air, behind the center of mass](explora-belly-forces.md) | 2026-12-24 | #962, #966 |
| [A prop's yaw torque per thrust is 0.0618 × its diameter at the median, 0.0430–0.0910 across props](prop-yaw-torque-per-diameter.md) | 2026-12-26 | #995 |
| [The Quail X4's weighed-parts inertia reads 0.891 / 0.884 / 0.983 of its part-by-part sum](quail-x4-parts-inertia.md) | 2026-12-26 | #995 |
| [Under HIL at rate P 0.15 the least squares leaves 0.82–0.87 of the rate's change unexplained and reads 1–2 ticks for 3–4](hil-noise-dominated-windows.md) | 2026-12-26 | #306 |
| [A quiet least-squares fit reads a short motor lag beside a drag torque as a long lag its moment weights cancel](quiet-fit-cancels-short-lag.md) | 2026-12-27 | #1039 |
| [The least squares reads a 3-tick delay as 1 from 0.60 of the rate's change unexplained on a 3 s window, from 0.71 on an 8 s one](least-squares-short-delay-share.md) | 2026-12-27 | #1038 |
| [A little gyro noise costs the least squares a long motor lag: it reads the Quail X4's 60 ms as delay, and the design rings](least-squares-loses-long-lag.md) | 2026-12-29 | #959, #1055 |
| [The eXplora's roll can fit a 110 ms motor lag; cancelling it whole stops its rate steps short](explora-roll-lag.md) | 2026-12-27 | #1051 |
| [RealFlight holds a corner of the Quail X4's box down while the rest of it lifts](quail-x4-corner-hold.md) | 2026-12-27 | #985, #1028 |
| [The eXplora tops out at 18.9 m/s level; asked for more, it sinks 11 m](explora-top-speed.md) | 2026-12-30 | #1110 |
| [The Titan Cobra tops out at 28.7 m/s level, and holds 24 on 0.83 of its pusher](titan-cobra-top-speed.md) | 2026-12-31 | #1110 |
| [Airspeed noise at cited levels costs the sim Alia at most 3 m entering cruise in still air, but 0.5% of reading can stall it in turbulence](airspeed-noise-entering-cruise.md) | 2026-12-30 | #1103 |
| [X-Plane's Alia swings its nose up to 40–49° slowing down in the back transition](xplane-alia-back-transition.md) | 2027-01-01 | #1152 |

## Format

```markdown
# <the fact, as a sentence or short title>

**Measured:** <date>, <simulator, model, field, script>. **Data:** #n.

<What was flown and what came out, with numbers.>

**So:** <its consequence in a phrase>, linking the rule it backs (skill or AGENTS.md section).

The rule itself lives where it is applied; a finding doesn't restate it.
```
