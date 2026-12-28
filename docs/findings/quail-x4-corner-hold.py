"""RealFlight's corner hold on the Quail X4 box (docs/findings/quail-x4-corner-hold.md).

Usage: python3 -I quail-x4-corner-hold.py <file.csv>...

Each file is either an open-loop capture (`channel-sweep-realflight`, `*.capture.csv`: all four
motors stepped together) or a recorder CSV of a closed-loop liftoff (`copter-auto-realflight
--record`). For each it prints a markdown row:

- capture: the motor step's command; how long the box keeps touching the ground after the step
  (until RealFlight's `is_touching_ground` reads 0 for 50 ms); the center of mass's rise, roll,
  and pitch when it lets go; the peak roll before then; the pitch acceleration over the 0.2 s
  after it lets go (the trim's, free of the ground).
- recorder: first motion (roll and pitch rates over 0.5 deg/s together); how long the lowest
  bottom corner of the box stays within 5 mm of its rest height after first motion (until it
  stays clear for 10 ticks); the center of mass's rise, roll, pitch, and tilt then; the peak
  tilt in the 2 s after first motion; the thrust's upward part over the weight at first motion
  its peak while the corner is down, and as it clears, estimated from the motor commands (each lagged 60 ms,
  thrust-to-weight `2.96 * command^1.50` shared by four motors). Times on the recorder's wall clock, which RealFlight's physics follows
  (realflight-physics-follows-the-wall.md).
"""

import csv
import math
import os
import sys

# The box: 310 x 310 mm, its bottom 72.6 mm below the center of mass (quail-x4-model).
HALF_SIDE_M = 0.155
BOTTOM_M = 0.0726
CORNERS = ((HALF_SIDE_M, -HALF_SIDE_M), (HALF_SIDE_M, HALF_SIDE_M),
           (-HALF_SIDE_M, -HALF_SIDE_M), (-HALF_SIDE_M, HALF_SIDE_M))
CLEAR_M = 0.005
CLEAR_TICKS = 10
RELEASED_S = 0.05
FREE_S = 0.2
FIRST_MOTION_RADPS = math.radians(0.5)
# The Quail X4's thrust curve (thrust_curve over its liftoff captures) and motor lag.
FULL_THRUST_TO_WEIGHT = 2.96
THRUST_EXPONENT = 1.5
MOTOR_LAG_S = 0.06
MOTORS = 4


def tilt_deg(roll_rad, pitch_rad):
    return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll_rad) * math.cos(pitch_rad)))))


def capture_row(path, rows):
    f = float
    step = next(i for i, r in enumerate(rows) if f(r["ch0"]) > 0.4)
    t0, agl0 = f(rows[step]["physics_time_s"]), f(rows[step]["altitude_agl_m"])
    after = rows[step:]
    end = None
    for i, r in enumerate(after):
        if r["is_touching_ground"] != "0":
            continue
        t = f(r["physics_time_s"])
        window = [x for x in after[i:] if f(x["physics_time_s"]) - t <= RELEASED_S]
        if all(x["is_touching_ground"] == "0" for x in window):
            end = i
            break
    if end is None:
        return "| %s | %.2f | – | – | – | – | – |" % (os.path.basename(path), f(rows[step]["ch0"]))
    r = after[end]
    peak_roll = max((abs(f(x["roll_deg"])) for x in after[: end + 1]), default=0.0)
    t_free = f(r["physics_time_s"])
    later = next(x for x in after[end:] if f(x["physics_time_s"]) - t_free >= FREE_S)
    pitch_accel = math.radians(f(later["pitch_rate_dps"]) - f(r["pitch_rate_dps"])) / (
        f(later["physics_time_s"]) - t_free)
    return "| %s | %.2f | %.3f | %.0f | %.1f | %.1f | %.1f | %.1f |" % (
        os.path.basename(path), f(rows[step]["ch0"]), f(r["physics_time_s"]) - t0,
        1000 * (f(r["altitude_agl_m"]) - agl0), f(r["roll_deg"]), f(r["inclination_deg"]), peak_roll,
        pitch_accel)


def lowest_corner_m(r, alt0):
    f = float
    roll, pitch, alt = f(r["roll"]), f(r["pitch"]), f(r["altitude"])
    # Height of each bottom corner above the ground, from the center of mass's altitude.
    return min(alt - (-math.sin(pitch) * x + math.sin(roll) * math.cos(pitch) * y
                      + math.cos(roll) * math.cos(pitch) * alt0) for x, y in CORNERS)


def recorder_row(path, rows):
    f = float
    i0 = next(i for i, r in enumerate(rows) if r["armed"] in ("1", "true"))
    w = rows[i0:i0 + 1000]
    t = [f(r["wall_s"]) - f(w[0]["wall_s"]) for r in w]
    alt0 = f(w[0]["altitude"])
    fm = next(k for k, r in enumerate(w)
              if abs(f(r["roll_rate"])) + abs(f(r["pitch_rate"])) > FIRST_MOTION_RADPS)
    clear = next(k for k in range(fm, len(w) - CLEAR_TICKS)
                 if all(lowest_corner_m(w[j], alt0) > CLEAR_M for j in range(k, k + CLEAR_TICKS)))
    r = w[clear]
    tilts = [tilt_deg(f(x["roll"]), f(x["pitch"])) for x in w]
    peak = max(tl for tl, tt in zip(tilts, t) if t[fm] <= tt <= t[fm] + 2.0)
    lift = lift_to_weight(w[:clear + 1], t)
    return "| %s | %.3f | %.3f | %.0f | %.1f | %.1f | %.1f | %.1f | %.2f | %.2f | %.2f |" % (
        os.path.basename(path), t[fm], t[clear] - t[fm], 1000 * (f(r["altitude"]) - alt0),
        math.degrees(f(r["roll"])), math.degrees(f(r["pitch"])), tilts[clear], peak, lift[fm],
        max(lift[fm:]), lift[clear])


def lift_to_weight(rows, t):
    """Each row's thrust, its upward part, over the weight, from the lagged motor commands."""
    f = float
    motors = [0.0] * MOTORS
    lift = []
    for k, r in enumerate(rows):
        follow = 1.0 - math.exp(-(t[k] - t[k - 1]) / MOTOR_LAG_S) if k else 0.0
        for j in range(MOTORS):
            motors[j] += follow * (f(r["motor_%d" % j]) - motors[j])
        thrust = sum(FULL_THRUST_TO_WEIGHT / MOTORS * max(m, 0.0) ** THRUST_EXPONENT for m in motors)
        lift.append(thrust * math.cos(f(r["roll"])) * math.cos(f(r["pitch"])))
    return lift


def main(paths):
    captures, recordings = [], []
    for path in paths:
        with open(path) as file:
            rows = list(csv.DictReader(file))
        (captures if "is_touching_ground" in rows[0] else recordings).append((path, rows))
    if captures:
        print("| Capture | Command | Touching, s | CG rise, mm | Roll, deg | Pitch, deg | Peak roll, deg"
              " | Pitch accel free, rad/s^2 |")
        print("|---|---|---|---|---|---|---|---|")
        for path, rows in captures:
            print(capture_row(path, rows))
    if recordings:
        if captures:
            print()
        print("| Recording | First motion, s | Corner down past it, s | CG rise, mm | Roll, deg | Pitch, deg"
              " | Tilt, deg | Peak tilt, deg | Lift/weight at first motion | Peak lift/weight down"
              " | Lift/weight as it clears |")
        print("|---|---|---|---|---|---|---|---|---|---|---|")
        for path, rows in recordings:
            print(recorder_row(path, rows))


if __name__ == "__main__":
    main(sys.argv[1:])
