# X-Plane's Alia swings its nose up to 40–49° slowing down in the back transition

**Measured:** four flights recorded by 2027-01-01, X-Plane 12, Alia 250, calm air: two of the Vegas
circuit (back transition from 45 m/s) and two lands begun in cruise (from 50 m/s). **Data:** #1152.

| Entry | Highest pitch | Airspeed there | Height against the entry | Pitch rate | Time |
|---|---|---|---|---|---|
| 45 m/s | 47.1° | 22.6 m/s | −4.6 to +7.8 m | −62 to +36 °/s | 17.4 s |
| 45 m/s | 48.7° | 22.9 m/s | −5.3 to +7.7 m | −60 to +35 °/s | 18.1 s |
| 50 m/s | 39.7° | 24.3 m/s | −0.2 to +14.9 m | −46 to +25 °/s | 22.9 s |
| 50 m/s | 45.2° | 23.4 m/s | −0.2 to +15.0 m | −49 to +37 °/s | 22.1 s |

The guidance asks for 17° at most. The nose holds about 15° with the lift rotors stopped while
the wing carries the Alia up. Near 33 m/s the wing no longer holds it, it sinks, and the air
meets the wing past 18°. The rotors spin back up as the nose starts up, and full elevator doesn't
stop it until about 23 m/s. Stall and rotors come together in every flight, so the recordings
don't say how much of the swing each makes.

What the recordings do say of the rotors:

- **They run down slowly.** Stopped as plane flight begins, they still lift 5.4–6.4 kN, half of
  that 2 s later, and nearly none by 6–7 s. Near hover their lag is 0.17 s.
- **Flying forward they pitch the nose up.** The moment per thrust, as an arm: 0.06 m at 2 m/s,
  0.10 m at 5 m/s, 0.12 m at 12–20 m/s, and 0.17 m at 32 m/s.

**So:** the sim's `alia250_back_transition()` carries both, and a stall moment sized to the 45 m/s
swings ([sim README](../../crates/lapwing-sim/README.md#limits)).
