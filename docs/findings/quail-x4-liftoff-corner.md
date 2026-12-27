# The Quail X4 tips onto a corner at liftoff when its integrators run on the ground, and the yaw loop answering the pivot takes that corner's motor

**Measured:** 2026-12-26, RealFlight, Quail X4, Eli Field, `copter-auto-realflight --airframe
quail-x4 flights/figure_eight.csv --end land`, each run cut by `watch_run` at 12 s; open-loop
captures by `channel-sweep-realflight --script`. **Data:** #985.

**The upset.** On some liftoffs the Quail X4 leaves the ground rotating about one bottom corner
of its fuselage box, which stays on the ground until 0.32–0.53 s after arming (0.16–0.37 s
past first motion, on the nine upsets without the thrust ramp; the box's lowest corner clearing 5 mm for 10 ticks) while the center of
mass rises. The roll and pitch moments pin at ±1 against the rotation and don't stop it until the
corner lets go; once free, the vehicle recovers as a free quad on its gains does. It peaked at
51° and 71° tilt in the first 2 s on two of nine earlier runs.

**Five arms, 20 runs each, flown round by round** (one run of each arm per round, so time and
host load fall on all alike). Peak tilt in the 2 s after first motion; over 10° is an upset.
Pinned ticks: ticks with a roll or pitch moment at ±1 in the 0.4 s after first motion.

| Arm | Build (on `main` efa9427858) | Over 10° | Worst three, ° | Median, ° | Mean pinned ticks |
|---|---|---|---|---|---|
| 0 | `main` | 3 of 20 | 179.6, 71.0, 10.1 | 0.8 | 13.3 |
| 2 | ground rates smoothed | 1 of 20 | 46.7, 7.4, 4.6 | 0.9 | 9.8 |
| 3 | integrators held and heading following the vehicle while lifting off, flown on the idle mark¹ | 0 of 20 | 4.2, 2.4, 2.2 | 0.9 | 4.2 |
| 4 | thrust ramped to hover over 1 s | 1 of 20 | 40.8, 5.4, 3.7 | 1.1 | 8.2 |
| 5 | 2, 3, and 4 together | 1 of 20 (49.8°, 1.34 s in, late in the ramp) | 49.8, 2.7, 2.5 | 0.7 | 5.0 |

¹ Arm 3 marked the liftoff idle: its integrators stayed at zero (as held still on a first
liftoff), the yaw rate loop's derivative restarted each tick, the yaw trim (0 on the Quail X4)
was left out, and the heading target followed the vehicle, so the setpoint flew on from
wherever the vehicle left the ground. Core's `lifting_off` mark flies a different heading:
the target and a leg's turn wait where they were, and once airborne the setpoint eases from
the vehicle's heading back onto the target; it also ends after 1 s. These 20 runs back the
integrators held, not core's mark; core's has yet to fly them (#985).

`main` also flew 20 runs in a batch of its own before the rounds (0 of 20 over 10°, 3.4° at
worst) and 10 runs alternated with build 9a7fe41340 (2 of 10: 74.1°, 53.1°; 9a7fe41340 0 of 10
there and 1 of 10, 37.1°, in a batch of its own): 5 of 50 on `main` in all, so 0 of 20 by
chance is about 1 in 8 at that rate (pooling `main`'s 50 with arm 3's 20, 0 of 20 against 5 of
50 comes about 1 in 6, Fisher's exact test 0.175). The evidence is that count, not the pinned
ticks: `main`'s three upsets hold 214 of its 266, and without them its 17 clean runs average
3.1 pinned ticks against arm 3's 4.2, both medians 2.

**Open loop, no controller** (5 runs each, all four motors at 0.3 for 1 s, then stepped):

- All four at 0.55: the vehicle pitches nose up 7.7–11.3° by 0.4 s after the step, most of
  it with the box still on the ground, and 22–55° by 0.6 s. Its hover holds the rear motors
  0.032 above the front: a nose-up trim moment. The `quail-x4-model` docs put about a quarter of
  it on a 1.4 mm aft center of mass; the rest is unexplained.
- The upset's motor pattern (front left 0.10, front right and rear left 0.75, rear right 0.50):
  it rolls left and pitches nose down, 24–35° of roll by 0.4 s, the way the thrust says. The
  ground doesn't hold the rear right corner on its own: the corner held only under the
  controller's history.

**Core's mark, flown** (2026-12-27, 20 full figure-eights on PR #1006's 8955420a, the yaw rate
loop uncapped): 1 of 20 over 10° (21.0°, run 13), the rest 6.4° at worst, all landed. The mark
ended on the airborne reading 0.32–0.42 s after arming on every run; the 1 s never bound.

**The yaw moment takes the righting motor.** On the quad X mixer (thrust factor 0.9, yaw ratio
2.5) a roll or pitch moment of 1 moves each motor 0.1 and a yaw moment of 1 moves it 0.25. Per
tick in the 0.6 s after arming, take the motor roll and pitch push up hardest (the one over the
held corner) and the share of that push the yaw term takes back; ticks counted where the push is
0.1 or more:

| Arm | Upsets | Peak \|yaw moment\|, upsets | Peak, clean runs | Ticks yaw takes over half the push: upsets / clean |
|---|---|---|---|---|
| `main` | 3 of 20 | 0.95, 0.84, 1.00 | 0.47 | 141 (41, 42, 58) / 7 |
| arm 3 | 0 of 20 | | 0.41 | 0 / 15 |
| 8955420a | 1 of 20 | 1.00 | 0.61 | 83 / 55 |

In run 13 the yaw moment climbs to 0.5–0.7 while the roll and pitch moments sit at −1 (from
0.30 s, still marked) and to 0.94 just after the mark ends; the rear right corner stays down
until 0.46 s, its motor at 0.48–0.55 while the motors beside it run 0.67–0.71. The yaw rate it
answers, −20 to −33°/s, is the vehicle turning about the held corner; the Quail X4's hover asks
no yaw moment (median 0.00 from 3 s to 8 s). Arm 3 ran the same yaw rate loop: its idle mark
restarted the heading loop's derivative (the Quail X4's is P only) and dropped the yaw trim
(0), and its integrators were zero either way, so its yaw path matched 8955420a's; its runs
simply turned less on the ground (0.41 at most). Replayed open loop on the same ticks, a cap of
0.2 on the yaw moment's move off its trim leaves no tick where yaw takes over half the push in
any of the 60 runs; a cap of 0.4 leaves 58 of the upsets' and 61 of the clean runs'.

The corner clears after the mark ends on 4 of the 20 runs, by 0.024–0.100 s, the four with the
most tilt (6.4°, 6.2°, 2.9°, 21.0°); on the other 16 it clears up to 0.032 s before.

**So:** while lifting off, core's copter guidance marks the setpoint `lifting_off` and the
stabilizer holds its integrators still (flying on the trim they hold, none after arming) and
flies the vehicle's own heading, until it reads airborne or 1 s has passed
(`GroundConfig::liftoff_hold`, on by default for every copter; `liftoff_hold_max_s`), and
the stabilizer caps the yaw moment's move off its trim at `liftoff_yaw_limit` (0.2) while the
mark lasts. On these
flights the airborne reading ends it, not the 1 s: the vehicle first moves 0.144–0.240 s after
arming and reads airborne 0.24–0.43 s after (a climb past 0.2 m/s or 0.25 m up, from the
recorded altitude), on every run without the thrust ramp, upsets included (arms 4 and 5 move
0.95 s in). An upset's corner lets go 0.04–0.14 s after
that reading, so its integrators run again with the corner still down, as arm 3's did; the
recorder's `landed` and `lifting_off` columns show when the mark drops. A trim moment from a
center of mass off the thrust center tips any liftoff toward one side; held, the integrators
can't wind up against the ground holding that side down. A thrust ramp (arm 4) made it no
better. `lapwing-sim`'s ground has no contact points, so it can't reproduce the corner (its
README's **Limits**).
