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
  that 2 s later, and nearly none by 6–7 s. Near hover their lag is 0.17 s. A lag that grows as
  one over the command, to at most 1.5 s, follows the four flights' mean within 0.27 kN rms over
  5 s; to at most 1.0 or 2.0 s it misses by 0.54 and 0.73.
- **Flying forward they pitch the nose up.** The moment per thrust, as an arm (medians):

  | Airspeed | Copter flight | Forward transition | Back transition |
  |---|---|---|---|
  | 1–3 m/s | 0.07 m | 0.06 m | |
  | 3–6 m/s | 0.10 m | 0.07 m | 0.10 m |
  | 9–12 m/s | 0.13 m | 0.12 m | 0.14 m |
  | 15–18 m/s | 0.20 m | 0.11 m | 0.22 m |
  | 30–34 m/s | | 0.18 m | |

  It isn't a clean law: past 15 m/s the moment falls as thrust rises. The sim's arm,
  `0.2 · u / (10 + V)`, comes within 0.03 m of the forward transition's from 3 m/s up (half of
  it at 2 m/s), sits up to 0.1 m under the other two, and adds 3–4° to the swing.

The 45 m/s flights asked for the back transition at a waypoint, the 50 m/s ones by a land; both
fly the same back transition.

**So:** the sim's `alia250_back_transition()` carries both, and a stall moment sized to the 45 m/s
swings ([sim README](../../crates/lapwing-sim/README.md#limits)).
