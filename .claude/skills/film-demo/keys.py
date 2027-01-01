# usage: keys.py <realflight.py> <hex virtual key>...
# Taps keys in RealFlight's window (72: F3, chase camera; 71: F2, nose; 70: F1, fixed).
# Refused while a flight program is connected.
import base64
import importlib.util
import sys

VM = "Windows 11"
spec = importlib.util.spec_from_file_location("realflight", sys.argv[1])
rf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rf)
rf.refuse_in_flight(VM)
# The skill's own typing script, up to where it reads its steps: finds the window and defines Tap.
head = rf.TYPE.split("if($steps[0].text")[0]
taps = "".join(f"Tap {int(k, 16)}; Start-Sleep -Milliseconds 500\n" for k in sys.argv[2:])
steps = base64.b64encode(b'[{"text":null,"wait":0}]').decode()
print(rf.guest(VM, head + taps + "'RESULT {}'\n", steps, tries=1))
