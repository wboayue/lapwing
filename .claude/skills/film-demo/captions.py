# usage: captions.py aerobatics <take dir> <script.csv> <cut start, s into rf.mp4>
#        captions.py qgc <take dir> <plan> <cut start, s into rf.mp4>
#        captions.py xplane <take dir> <plan> <cut start, s into xp.mp4>
# Prints the cut's captions as SRT: timed from the take's own recording, their numbers read from
# the script or plan it flew. Exits 1 if the take doesn't match that script or plan.
import csv
import datetime
import json
import re
import sys

REPO = "github.com/wboayue/lapwing"
# A maneuver's caption comes up this much before it, to be read first.
LEAD_S = 0.7
GAP_S = 0.1
# A caption the next one leaves less time than this is dropped: too short to read.
MIN_SHOWN_S = 0.5
# csv `mode` values (core's FlightMode).
COPTER, PLANE, TO_PLANE, TO_COPTER = "0", "1", "2", "3"


def epoch(log_line):
    return datetime.datetime.fromisoformat(log_line[1:24] + "+00:00").timestamp()


def first_line(path, text):
    with open(path) as f:
        return next((line for line in f if text in line), None) or sys.exit(f"no '{text}' in {path}")


def first(items, what):
    found = next(iter(items), None)
    return sys.exit(f"the take has no {what}") if found is None else found


def maneuver_text(maneuver):
    kind, _, value = maneuver.partition(":")
    value = float(value)
    if kind == "roll":
        return f"Roll {'right' if value > 0 else 'left'}, {abs(value):g}°/s"
    if kind == "loop":
        return f"{'Inside' if value > 0 else 'Outside'} loop, {abs(value):g} m radius"
    sys.exit(f"no caption for the maneuver {maneuver}")


def aerobatics(take, script, video_start):
    """Captions as (start s, seconds shown, text), from the recorder CSV and the script's rows."""
    with open(script) as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    with open(f"{take}/flight.csv") as f:
        ticks = [(float(r["wall_s"]), r["mode"], r["sp_kind"], r["armed"]) for r in csv.DictReader(f)]
    # The CSV counts from the flight's start: the log's first transition puts it on the clock.
    to_plane = first((t for t, mode, _, _ in ticks if mode == TO_PLANE), "transition to plane")
    offset = epoch(first_line(f"{take}/flight.log", "flight mode ToPlane")) - to_plane - video_start

    to_copter = first((t for t, mode, _, _ in ticks if mode == TO_COPTER), "transition back")
    hover = first((t for t, mode, _, _ in ticks if t > to_copter and mode == COPTER), "hover at the end")
    disarm = first((t for t, _, _, armed in ticks if t > hover and armed == "0"), "disarm")
    starts = [b[0] for a, b in zip(ticks, ticks[1:]) if b[2] == "plane_rate" != a[2]]
    flown = [r["maneuver"] for r in rows if r["maneuver"]]
    if len(starts) != len(flown):
        sys.exit(f"the take flew {len(starts)} maneuvers, {script} has {len(flown)}")

    cruise = first((r for r in rows if r["regime"] == "plane"), "plane row")
    captions = [
        # The cut can start in the climb, a few seconds from the transition: both fit before it.
        (0.3 - offset, 3, "eXplora tailsitter, RealFlight simulator\nNo pilot input"),
        (3.4 - offset, 4.5, f"Vertical takeoff to {float(rows[0]['altitude']):g} m"),
        (to_plane, 4, "Transition to forward flight"),
        (to_plane + 8, 5, f"Cruise at {float(cruise['altitude']):g} m and {float(cruise['cruise_speed']):g} m/s"),
        *((t - LEAD_S, 4.5, maneuver_text(m)) for t, m in zip(starts, flown)),
        (to_copter, 4.5, "Transition back to hover"),
        (hover + 4, 5, "Vertical descent and landing"),
        (disarm, 5, f"Landed, disarmed by itself\n{REPO}"),
    ]
    return [(t + offset, shown, text) for t, shown, text in captions]


def mission(take, plan, video_start, title, route):
    """Captions as (start s, seconds shown, text), from the pilot's events and the plan's items.
    `title` says what flies and in which simulator, `route` what its plane legs fly."""
    with open(plan) as f:
        items = json.load(f)["mission"]["items"]
    with open(f"{take}/pilot.events") as f:
        events = [json.loads(line) for line in f]
    armed = first((e["time_s"] for e in events if e["event"] == "armed" and e["armed"]), "arming")
    offset = epoch(first_line(f"{take}/pilot.log", "event: Armed")) - armed - video_start

    def mode(name):
        return first((e["time_s"] for e in events if e["event"] == "mode" and e["flight_mode"]["mode"] == name), name)

    def mode_after(t, name):
        return first((e["time_s"] for e in events if e["event"] == "mode" and e["time_s"] > t and e["flight_mode"]["mode"] == name), name)

    missions = [e for e in events if e["event"] == "mission"]
    if first(missions, "mission")["total"] != len(items):
        sys.exit(f"the take flew {missions[0]['total']} items, {plan} has {len(items)}")
    start = missions[0]["time_s"]
    land = first((e["time_s"] for e in events if e["event"] == "mode" and e["mode"] == "Land"), "landing")
    done = first((e["time_s"] for e in missions if e["state"] == "complete"), "mission complete")
    to_plane, to_copter = mode("ToPlane"), mode("ToCopter")
    # Each plane waypoint is reached as the next item starts; QGC numbers items from 1.
    reached = [
        (e["time_s"], e["item"])
        for e in missions
        if to_plane < e["time_s"] < to_copter - 1 and items[e["item"] - 1]["command"] == 16
    ]
    transitions = [n for n, i in enumerate(items) if i["command"] == 3000]
    if len(transitions) != 2:
        sys.exit(f"{plan} has {len(transitions)} transitions, not one each way")
    takeoff = first((i["params"][6] for i in items if i["command"] == 84), "VTOL takeoff")
    # The plane legs' height and speed: a plan can fly a hover leg, slower, before them.
    plane_leg = first((n for n, i in enumerate(items) if i["command"] == 16 and n > transitions[0]), "plane leg")
    cruise = first((i["params"] for i in reversed(items[:plane_leg]) if i["command"] == 178), "speed item")
    height = items[plane_leg]["params"][6]
    # A plan that hovers home from afar ends in a waypoint straight below the one before it.
    below = next((n for n in range(transitions[1], len(items)) if items[n]["command"] == items[n - 1]["command"] == 16
                  and items[n]["params"][4:6] == items[n - 1]["params"][4:6]), None)
    if below is None:
        homeward = [(to_copter + 7, 5.5, "Descending over home")]
    else:
        descent = first((e["time_s"] for e in missions if e["item"] == below), "descent over home")
        homeward = [(mode_after(to_copter, "Copter"), 5, "Flying home on the lift rotors"), (descent, 5.5, "Descending over home")]

    captions = [(0.3 - offset, 2.5, title)]
    # Over HTTP the mission's start arms, so the arming follows it.
    if armed < start:
        captions += [
            (armed, 3, "Armed from QGroundControl"),
            (start, 3, "Mission start: no input from here on"),
        ]
    else:
        captions += [(start, 3, "Mission started over HTTP\nQGroundControl only watches")]
    captions += [
        (start + 3.1, 5, f"Vertical takeoff to {takeoff:g} m"),
        (to_plane, 4.5, "Transition to forward flight"),
        # The Alia takes half a minute to get onto its wing.
        (max(to_plane + 7.5, mode_after(to_plane, "Plane")), 5, f"{route} at {height:g} m and {cruise[1]:g} m/s"),
        *((t, 4, f"Waypoint {n} reached") for t, n in reached),
        (to_copter, 4.5, "Transition back to hover"),
        *homeward,
        (land, 5, "Vertical landing"),
        (done, 4.8, f"Disarmed by itself, mission complete\n{REPO}"),
    ]
    return [(t + offset, shown, text) for t, shown, text in captions]


def stamp(t):
    ms = round(t * 1000)
    return f"{ms // 3600000:02}:{ms // 60000 % 60:02}:{ms // 1000 % 60:02},{ms % 1000:03}"


def srt(captions):
    """SRT text, each caption cut short where the next one starts."""
    captions = sorted(captions)
    nexts = [c[0] for c in captions[1:]] + [float("inf")]
    kept = []
    for caption, after in zip(captions, nexts):
        if after - GAP_S - caption[0] >= MIN_SHOWN_S:
            kept.append((caption, after))
        else:
            print(f"dropped the caption {caption[2]!r} at {caption[0]:.1f} s: too short to read", file=sys.stderr)
    return "\n".join(
        f"{n}\n{stamp(t)} --> {stamp(min(t + shown, after - GAP_S))}\n{text}\n"
        for n, ((t, shown, text), after) in enumerate(kept, 1)
    )


def qgc(take, plan, video_start):
    return mission(take, plan, video_start, "eXplora tailsitter, RealFlight simulator", "Plane circuit")


def xplane(take, plan, video_start):
    return mission(take, plan, video_start, "Alia 250 eVTOL over Las Vegas\nX-Plane 12 simulator", "Up the Strip")


# Each video's captions, and the recording its cut starts in.
VIDEOS = {"aerobatics": (aerobatics, "rf"), "qgc": (qgc, "rf"), "xplane": (xplane, "xp")}
kind, take, source, cut_start = sys.argv[1:]
captions, picture = VIDEOS[kind]
with open(f"{take}/{picture}.rec") as f:
    recording = float(re.search(r"recording from ([\d.]+)", f.read())[1])
print(srt(captions(take, source, recording + float(cut_start))), end="")
