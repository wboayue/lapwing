# usage: xplane.py check [--sound]       exits 0 if X-Plane answers, with --sound only if its sound is on;
#                                        1 if not (says why)
#        xplane.py load <plan>           replaces X-Plane's open flight: the Alia at the plan's takeoff
#                                        point, its payload aboard, in chase view
#        xplane.py overlay <box> <cross> opacity of the mouse yoke's white box and crosshair, drawn over
#                                        the picture; prints what they were, to put back
# X-Plane 12.4+, through its web API (port 8086) and its UDP commands (49000).
import json
import math
import socket
import sys
import time
import urllib.parse
import urllib.request

API = "http://127.0.0.1:8086/api"
ALIA = "Aircraft/Laminar Research/BETA Technologies Alia-250/ALIA-250.acf"
# The load `airframes::alia250()` is tuned at: X-Plane leaves the payload out after another aircraft.
PAYLOAD_KG = [70.772, 70.772, 141.544]
WEIGHT_KG, WEIGHT_MARGIN_KG = 2857, 10
# Las Vegas Boulevard runs north from the start: the nose near it turns little in the climb.
HEADING_DEG = 355
START_MARGIN_M = 5
CALM_MPS = 0.5
OVERLAY = ["sim/private/controls/mouse_yoke/alpha_rect", "sim/private/controls/mouse_yoke/alpha_joys"]


def request(path, body=None, method=None):
    headers = {"Accept": "application/json", "Content-Type": "application/json"}
    data = None if body is None else json.dumps(body).encode()
    with urllib.request.urlopen(urllib.request.Request(API + path, data, headers, method=method), timeout=60) as r:
        return json.loads(r.read() or "null")


def dataref(name):
    found = request("/v2/datarefs?" + urllib.parse.urlencode({"filter[name]": name}))["data"]
    return f"/v2/datarefs/{found[0]['id']}/value"


def read(name):
    return request(dataref(name))["data"]


def check(sound):
    sound_on = read("sim/operation/sound/sound_on")
    if sound and not sound_on:
        sys.exit("X-Plane's sound is off: turn it on in its settings")


def load(plan):
    with open(plan) as f:
        lat, lon = json.load(f)["mission"]["items"][0]["params"][4:6]
    request("/v3/flight", {"data": {
        "lle_ground_start": {"latitude": lat, "longitude": lon, "heading_true": HEADING_DEG},
        "aircraft": {"path": ALIA},
        "weight": {"payload_weight_in_kilograms": PAYLOAD_KG, "fueltank_weight_in_kilograms": [0] * 9},
    }}, "POST")
    time.sleep(15)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(b"CMND\0sim/view/chase\0", ("127.0.0.1", 49000))
    north_m = math.radians(read("sim/flightmodel/position/latitude") - lat) * 6371000
    east_m = math.radians(read("sim/flightmodel/position/longitude") - lon) * 6371000 * math.cos(math.radians(lat))
    off_m = math.hypot(north_m, east_m)
    weight_kg = read("sim/flightmodel/weight/m_total")
    wind_mps = read("sim/weather/aircraft/wind_now_speed_msc")
    print(f"Alia {off_m:.1f} m from the plan's takeoff, {weight_kg:.0f} kg, wind {wind_mps:.1f} m/s")
    if off_m > START_MARGIN_M:
        sys.exit("X-Plane put the Alia elsewhere")
    if abs(weight_kg - WEIGHT_KG) > WEIGHT_MARGIN_KG:
        sys.exit(f"the Alia should weigh {WEIGHT_KG} kg")
    if wind_mps > CALM_MPS:
        sys.exit("not calm: set X-Plane's weather to clear, with no wind")


def overlay(opacities):
    print(*(read(name) for name in OVERLAY))
    for name, value in zip(OVERLAY, opacities):
        request(dataref(name), {"data": float(value)}, "PATCH")


match sys.argv[1:]:
    case ["check"]: action = lambda: check(sound=False)
    case ["check", "--sound"]: action = lambda: check(sound=True)
    case ["load", plan]: action = lambda: load(plan)
    case ["overlay", box, cross]: action = lambda: overlay([box, cross])
    case _: sys.exit("usage: xplane.py check [--sound] | load <plan> | overlay <box> <cross>")
try:
    action()
except OSError as e:
    sys.exit(f"X-Plane's web API: {e}")
