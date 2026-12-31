#!/usr/bin/env python3
"""Sets RealFlight Evolution's model, field, wind, and turbulence through its console, from a Mac
running it in a Parallels VM. See SKILL.md beside this file.

  realflight.py status
  realflight.py set [--field NAME] [--vehicle NAME] [--wind-kph N] [--wind-deg N]
                    [--turbulence-pct N] [--picture FILE] [--minimize]
  realflight.py console COMMAND... [--picture FILE]
  realflight.py minimize | restore

Prints one JSON object. Exits 0 done (`check` names what only the picture confirms), 1 RealFlight
didn't take a setting or the window didn't follow, 2 usage, 3 RealFlight, its VM, or its window
can't be reached, 4 refused (a flight is running, the command quits RealFlight or wipes its
settings, or the text can't be typed).
"""
import argparse
import base64
import gzip
import json
import os
import re
import struct
import subprocess
import sys
import tempfile
import time

BRIDGE_PORT, LINK_PORT = 8080, 18083
LOAD_FIELD_S = 12
LOAD_VEHICLE_S = 7
REFUSED = {"quit", "exit", "resettodefaults", "purgetemporaryfiles", "technicalsupport", "exec"}

WINDOW = r"""
Add-Type @"
using System; using System.Runtime.InteropServices;
public class U {
[DllImport("user32.dll")] public static extern void keybd_event(byte v, byte s, uint f, UIntPtr e);
[DllImport("user32.dll")] public static extern uint MapVirtualKey(uint c, uint t);
[DllImport("user32.dll")] public static extern short VkKeyScan(char c);
[DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
[DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
[DllImport("user32.dll")] public static extern bool IsIconic(IntPtr h);
[DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int n); }
"@
$p=Get-Process RealFlight64 -ErrorAction SilentlyContinue | Select-Object -First 1
if(-not $p){ 'RESULT {"error":"RealFlight is not running"}'; exit }
$h=$p.MainWindowHandle
"""

STATUS = WINDOW + r"""
$ini="$([Environment]::GetFolderPath('MyDocuments'))\RealFlight Evolution\RealFlight64.ini"
$t=Get-Content $ini
function V($k){ $m=$t | Select-String -Pattern "^$k=\w+:(.*)$" | Select-Object -First 1; if($m){ $m.Matches[0].Groups[1].Value } }
# Read from Windows' table: connecting to the bridge, even to probe it, drops the client flying.
function Port($state,$port){ [bool](Get-NetTCPConnection -LocalPort $port -State $state -ErrorAction SilentlyContinue) }
$age=[int]((Get-Date)-(Get-Item $ini).LastWriteTime).TotalSeconds
'RESULT ' + (@{vehicle=(V 'CurrentVehicle'); field=(V 'CurrentAirportBaseName'); turbulence=(V 'MicroTurbulenceStrengthFactor'); bridge_up=(Port 'Listen' BRIDGE); bridge_client=(Port 'Established' BRIDGE); link_up=(Port 'Listen' LINK); saved_s_ago=$age; minimized=[U]::IsIconic($h)} | ConvertTo-Json -Compress)
""".replace("BRIDGE", str(BRIDGE_PORT)).replace("LINK", str(LINK_PORT))

SHOW = WINDOW + r"""
if(ARG){ if([U]::IsIconic($h)){ [void][U]::ShowWindow($h,9) }; [void][U]::SetForegroundWindow($h) } else { [void][U]::ShowWindow($h,6) }
Start-Sleep -Milliseconds 900
'RESULT ' + (@{minimized=[U]::IsIconic($h); front=([U]::GetForegroundWindow() -eq $h)} | ConvertTo-Json -Compress)
"""

# Types steps, each {text, wait in ms}; a null text is the console key alone. Before the first
# text it clears what an interrupted call left on the line. Stops, typing no more, the moment
# RealFlight isn't in front.
TYPE = WINDOW + r"""
$steps=[Text.Encoding]::UTF8.GetString([Convert]::FromBase64String('ARG')) | ConvertFrom-Json
[void][U]::SetForegroundWindow($h); Start-Sleep -Milliseconds 400
function Key($v,$f){ [U]::keybd_event($v,[U]::MapVirtualKey($v,0),$f,[UIntPtr]::Zero) }
function Tap($v,$ms=45){ if([U]::GetForegroundWindow() -ne $h){ Key 16 2; 'RESULT {"error":"RealFlight lost focus while typing"}'; exit }
  Key $v 0; Start-Sleep -Milliseconds $ms; Key $v 2; Start-Sleep -Milliseconds $ms }
if($steps[0].text -ne $null){ foreach($i in 1..80){ Tap 8 15 } }
foreach($s in $steps){
  if($s.text -eq $null){ Tap 192 } else {
    foreach($c in $s.text.ToCharArray()){ $k=[U]::VkKeyScan($c); $shift=($k -shr 8) -band 1
      if($shift){ Key 16 0 }; Tap ([byte]($k -band 255)); if($shift){ Key 16 2 } }
    Tap 13 }
  Start-Sleep -Milliseconds $s.wait }
'RESULT {}'
"""

UNPACK = (
    "$g=New-Object IO.Compression.GzipStream((New-Object IO.MemoryStream(,[Convert]::FromBase64String('PACKED'))),"
    "[IO.Compression.CompressionMode]::Decompress);"
    "& ([scriptblock]::Create((New-Object IO.StreamReader($g)).ReadToEnd()))"
)

FIND_WINDOW = """
import CoreGraphics
for w in CGWindowListCopyWindowInfo([.optionAll], kCGNullWindowID) as! [[String: Any]] {
  if w["kCGWindowOwnerName"] as? String == "Parallels Desktop", w["kCGWindowName"] as? String == CommandLine.arguments[1],
     w["kCGWindowIsOnscreen"] as? Bool == true { print(w["kCGWindowNumber"]!); break } }
"""


class Failed(Exception):
    def __init__(self, code, why):
        super().__init__(why)
        self.code = code


def guest(vm, script, arg="", tries=4):
    """Runs a PowerShell script in the VM as its user, returning its RESULT line's object.

    About 1 in 10 `prlctl exec` calls fails before the script starts, so a call with no answer is
    made again: only pass more than one try to a script that can run twice.
    """
    # Compressed: `prlctl exec` refuses a command line past about 4,000 characters.
    packed = base64.b64encode(gzip.compress(script.replace("ARG", arg).encode())).decode()
    command = ["prlctl", "exec", vm, "--current-user", "powershell", "-NoProfile", "-Command", UNPACK.replace("PACKED", packed)]
    for left in reversed(range(tries)):
        try:
            run = subprocess.run(command, capture_output=True, text=True, errors="replace", timeout=90)
        except (OSError, subprocess.TimeoutExpired) as e:
            raise Failed(3, f"can't run in the VM: {e}")
        found = re.search(r"^RESULT (.*)$", run.stdout, re.M)
        if found:
            break
        if left:
            time.sleep(1)
    else:
        raise Failed(3, f"no answer from the VM: {(run.stdout + run.stderr).strip()[-300:]}")
    result = json.loads(found.group(1))
    if "error" in result:
        raise Failed(3, result["error"])
    return result


def capture(vm, png):
    """Pictures the VM's window on the Mac: a capture inside Windows misses RealFlight's 3D view."""
    with tempfile.NamedTemporaryFile("w", suffix=".swift") as f:
        f.write(FIND_WINDOW)
        f.flush()
        window = subprocess.run(["swift", f.name, vm], capture_output=True, text=True).stdout.strip()
    if not window:
        raise Failed(3, f"no visible Parallels window named {vm!r}")
    run = subprocess.run(["screencapture", "-x", "-o", f"-l{window}", png])
    if run.returncode or not os.path.exists(png):
        raise Failed(3, "can't picture the window: allow Screen Recording for the terminal")


def console_open(png):
    """Whether the console's title bar, blue across nearly the whole window, is in the picture."""
    with tempfile.TemporaryDirectory() as folder:
        bmp = os.path.join(folder, "w.bmp")
        subprocess.run(["sips", "-Z", "664", "-s", "format", "bmp", png, "--out", bmp], capture_output=True, check=True)
        data = open(bmp, "rb").read()
    start, = struct.unpack_from("<I", data, 10)
    width, height = struct.unpack_from("<ii", data, 18)
    size = struct.unpack_from("<H", data, 28)[0] // 8
    row = (width * size + 3) // 4 * 4
    for y in range(abs(height)):
        blue = 0
        for x in range(0, width, 8):
            b, g, r = data[start + y * row + x * size:][:3]
            blue += b > 200 and 100 < g < 180 and r < 120  # Loose: the display's color profile shifts it.
        if blue > 0.85 * len(range(0, width, 8)):
            return True
    return False


def running_flights(processes):
    """The RealFlight examples in `ps` output: the program itself, or the `cargo run` building it.

    Matched on the program, not the whole line: another agent's shell can name an example.
    """
    flight = re.compile(r"\s*\d+ (\S*/)?([a-z0-9-]+-realflight(\s|$)|cargo (\+\S+ )?run\b.*-realflight\b)")
    return [line.strip() for line in processes.splitlines() if flight.match(line)]


def refuse_in_flight(vm):
    here = running_flights(subprocess.run(["ps", "-axo", "pid=,command="], capture_output=True, text=True, check=True).stdout)
    if here:
        raise Failed(4, f"a RealFlight run is going: {here[0][:200]}")
    if guest(vm, STATUS)["bridge_client"]:
        raise Failed(4, "a client is connected to RealFlight's bridge: a run started elsewhere?")


def refuse_untypable(commands):
    for c in commands:
        # A newline would type as Enter and run what follows it as another command; ` and ~ are the
        # console's own key, which closes it and leaves the rest of the text to RealFlight's shortcuts.
        if not c.strip() or not c.isascii() or not c.isprintable() or set(c) & set("`~") or c.split()[0].lower() in REFUSED:
            raise Failed(4, f"refused: {c!r}")


def type_commands(vm, steps, picture, tries):
    """Types the commands into the console, opening it if closed, and closes it after a picture.

    `tries` over 1 can type them again after a lost answer: only for commands that can run twice.
    """
    refuse_untypable([text for text, _ in steps])
    refuse_in_flight(vm)
    if not guest(vm, SHOW, "$true")["front"]:
        raise Failed(3, "RealFlight didn't come to the front")

    def console(want_open):
        """Presses the console key until the picture shows the console as wanted."""
        for _ in range(4):
            capture(vm, state)
            if console_open(state) == want_open:
                return
            try:
                guest(vm, TYPE, encoded([(None, 700)]), tries=1)
            except Failed:
                pass  # The next picture says whether the key got there.
        raise Failed(3, f"the console didn't {'open' if want_open else 'close'}")

    def encoded(steps):
        return base64.b64encode(json.dumps([{"text": t, "wait": w} for t, w in steps]).encode()).decode()

    with tempfile.TemporaryDirectory() as folder:
        state = os.path.join(folder, "state.png")
        console(True)
        guest(vm, TYPE, encoded(steps), tries)
        capture(vm, picture)
        console(False)


def status(vm):
    s = guest(vm, STATUS)
    turbulence = s.pop("turbulence")
    s["turbulence_pct"] = None if turbulence is None else round(100 * float(turbulence), 1)
    return s


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vm", default="Windows 11", help="the Parallels VM's name")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status")
    commands.add_parser("minimize")
    commands.add_parser("restore")
    set_ = commands.add_parser("set")
    set_.add_argument("--field")
    set_.add_argument("--vehicle")
    set_.add_argument("--wind-kph", type=int)
    set_.add_argument("--wind-deg", type=int)
    set_.add_argument("--turbulence-pct", type=int)
    set_.add_argument("--minimize", action="store_true", help="minimize RealFlight after")
    console = commands.add_parser("console")
    console.add_argument("commands", nargs="+")
    for p in (set_, console):
        p.add_argument("--picture", default=os.path.join(tempfile.gettempdir(), "realflight.png"))
    a = parser.parse_args()

    out, ok = {}, True
    if a.command in ("minimize", "restore"):
        refuse_in_flight(a.vm)
        out = guest(a.vm, SHOW, "$true" if a.command == "restore" else "$false")
        ok = out["front"] if a.command == "restore" else out["minimized"]
    elif a.command == "console":
        type_commands(a.vm, [(c, 500) for c in a.commands], a.picture, tries=1)
        out = {"picture": a.picture, "check": "the console's answers: read them in the picture"}
    elif a.command == "set":
        steps = [("loadMap " + a.field, 1000 * LOAD_FIELD_S)] if a.field else []
        steps += [("loadVehicle " + a.vehicle, 1000 * LOAD_VEHICLE_S)] if a.vehicle else []
        for name, value in (("windSpeed", a.wind_kph), ("windDirection", a.wind_deg), ("windTurbulence", a.turbulence_pct)):
            steps += [(f"{name} {value}", 300)] if value is not None else []
        if not steps:
            parser.error("set needs something to set")
        asked = {"field": a.field, "vehicle": a.vehicle, "turbulence_pct": a.turbulence_pct}
        type_commands(a.vm, steps + [("windSpeed", 200), ("windDirection", 200), ("saveSettings", 1500)], a.picture, tries=4)
        out = status(a.vm)
        wrong = {k: v for k, v in asked.items() if v is not None and out[k] != v}
        if out["saved_s_ago"] > 60:
            wrong["saved_s_ago"] = "RealFlight didn't save its settings"
        ok = not wrong
        out.update(picture=a.picture, wrong=wrong)
        if a.wind_kph is not None or a.wind_deg is not None:
            out["check"] = "wind speed and direction: read them in the picture"
        if a.minimize:
            out["minimized"] = guest(a.vm, SHOW, "$false")["minimized"]
            ok = ok and out["minimized"]
    else:
        out = status(a.vm)
    print(json.dumps(out))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    try:
        main()
    except Failed as e:
        print(json.dumps({"error": str(e)}))
        sys.exit(e.code)
    except (OSError, subprocess.CalledProcessError, ValueError, KeyError, struct.error) as e:
        print(json.dumps({"error": f"{type(e).__name__}: {e}"}))
        sys.exit(3)
