# RealFlight's physics follows the wall clock, whatever the exchange rate

**Measured:** 2026-12-14, RealFlight, QuadCopterX on the ground with the motors off, through the
proxy: exchanges paced at 250, 190, 150, 100, and 50 Hz for 10 s each, then an aircraft reset.
**Data:** #874.

Over every rate, `current_physics_time_s` advanced 0.999–1.002 s per second of the host's clock;
each exchange's step grew with the time between exchanges:

| Paced at | Achieved | Physics s per wall s | Mean step | Longest step |
|---|---|---|---|---|
| 250 Hz | 205 Hz | 0.999 | 4.9 ms | 39 ms |
| 190 Hz | 181 Hz | 1.002 | 5.5 ms | 42 ms |
| 150 Hz | 144 Hz | 1.000 | 6.9 ms | 37 ms |
| 100 Hz | 100 Hz | 1.000 | 10.05 ms | 33 ms |
| 50 Hz | 50 Hz | 1.000 | 20.0 ms | 43 ms |

The reset didn't move the clock back: one exchange stepped 100 ms, then it ran on.
`current_physics_speed_multiplier` read 1 and `is_locked` false throughout.

**So:** a host that ticks slower than the loop's rate gives each tick more physics than its
nominal `dt`; the RealFlight examples follow the simulator's clock instead
([flight loop](../architecture/flight-loop.md#real-time-loop-management)).
