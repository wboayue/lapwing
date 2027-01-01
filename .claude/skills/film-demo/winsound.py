# usage: winsound.py <realflight.py> read|mute|unmute
# Reads or sets Windows' mute in the VM. Prints <was muted: 0|1> <RealFlight's sound: Yes|No>
# <its airport sounds: Yes|No>, the settings as RealFlight last saved them.
import importlib.util
import pathlib
import sys

spec = importlib.util.spec_from_file_location("realflight", sys.argv[1])
rf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rf)
script = pathlib.Path(__file__).with_name("winsound.ps1").read_text()
try:
    r = rf.guest("Windows 11", script, {"read": "-1", "mute": "1", "unmute": "0"}[sys.argv[2]])
except rf.Failed as e:
    sys.exit(f"Windows' sound: {e}")
print(r["was_muted"], r["sound"] or "?", r["airport"] or "?")
