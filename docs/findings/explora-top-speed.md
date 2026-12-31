# The eXplora tops out at 18.9 m/s level; asked for more, it sinks 11 m

**Measured:** 2026-12-30, RealFlight, eXplora VTOL, Eli Field, calm,
`flights/explora_top_speed.csv` (80 m legs asking for 24 m/s), one run at each airspeed limit
(`PGUID_ASPD_MAX` and `PSTAB_ASPD_MAX`). **Data:** #1110.

| Limit | Speed on the first fast leg | Thrust setpoint | Height | Outcome |
|---|---|---|---|---|
| 25 m/s | peaks at 19.6 diving, then 18.9 by its end, sinking 0.05 m/s | 1.0 (motors 0.9) | 80.2 → 69.3 m | circled the leg's waypoint until stopped, 518 s |
| 18 m/s | 17.9–18.1 | 0.90–0.91 | 79.0–80.2 m | flew every leg, 79.0–81.4 m, and transitioned back |

- **The sink:** past its top speed, thrust sits at full and total energy control shares the
  speed it can't reach between speed and height. A plane leg's waypoint counts as reached within
  10 m of its altitude (`DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M`); 11–12 m low, it never did.
- **The spare thrust shrinks in flight**, probably as the battery sags. At 18 m/s on the second
  leg the setpoint rose from 0.91 to 0.96 in 60 s, and it touched 1.0 for 0.8 s in a corner. At
  full thrust, circling the waypoint banked 37–42°, the speed fell from 18.6 to 17.6 m/s in
  500 s, under 18 after 230 s of it. Level flight at 18 m/s late in a battery wasn't flown.
- **The sim eXplora does the same:** asked for 24 m/s under a 25 m/s limit it sinks 11.0 m and
  levels at 18.96 m/s; under 18 it strays 1.2 m and holds 18 m/s on 0.90 of thrust. It has no
  battery, so its top speed doesn't fall.

ArduPilot advises the same margin: `AIRSPEED_MAX` (ArduPlane's `Parameters.cpp`; `ARSPD_FBW_MAX`
before 4.5) a little under the level speed at full throttle, and at least half again
`AIRSPEED_MIN`. 18 m/s is 5% under this top speed and twice the eXplora's 9 m/s minimum.

**So:** the eXplora's airspeed limit is 18 m/s (`EXPLORA_MAX_AIRSPEED_MPS`,
`crates/lapwing-sitl-realflight/src/airframes.rs`), and an airframe's limit needs its top speed
measured first.
