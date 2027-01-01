# The Titan Cobra tops out at 28.7 m/s level, and holds 24 on 0.83 of its pusher

**Measured:** 2026-12-31, RealFlight, Titan Cobra VTOL, Eli Field, calm, fast plane legs at 80 m
(`flights/cobra_fast_legs.csv`, its fast legs at the speed asked for), one run a row.
**Data:** #1110.

| Limit (`PGUID_ASPD_MAX`, `PSTAB_ASPD_MAX`) | Asked for | Speed held | Pusher | Height | Outcome |
|---|---|---|---|---|---|
| 18 m/s | 24 m/s | 18.0 m/s | 0.62 | 79.8–80.3 m | flew every leg, landed |
| 24 m/s | 24 m/s | 24.0 m/s, for 45 s | 0.83 | 79.8–80.1 m | flew every leg, landed |
| 45 m/s | 40 m/s | none: 27.3 m/s as the pusher reached 1.0, then faster only by sinking | 1.0 | 79.8 m, then sinking | stopped at the 20 m floor |

- **The top speed is from the energy balance at full pusher:** height plus v²/2g, over 1 s
  windows, still grew 1.7 m/s at 27.3 m/s, held at 28.7, and fell 1.5 m/s at 29.9.
- **Asked for more, it trades height for speed:** it sank 0.8 m/s at 28.4 m/s, 1.9 at 29.9, and
  2.8 at 30.8 in a turn. Total energy control shares the speed it can't reach between speed and
  height, as on the [eXplora](explora-top-speed.md), and the Cobra circled the leg's waypoint at
  45° of bank down to the floor.
- **Not flown:** 24 m/s in wind, or late in a battery.

24 m/s is 16% under the top speed and above the 18 m/s `ARSPD_FBW_MAX` in the model's ArduPilot
parameters.

**So:** the Cobra's airspeed limit is 24 m/s (`COBRA_MAX_AIRSPEED_MPS`,
`crates/lapwing-sitl-realflight/src/airframes.rs`).
