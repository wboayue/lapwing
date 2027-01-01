# usage: times.py <pilot.log> <qgc.rec> <rf.rec|xp.rec>
# Prints where the cut starts in each recording and its length, in seconds: from 3 s before the
# first arming (or the later recording's start) to 5 s after the last disarm.
import datetime
import re
import sys


def started(path):
    with open(path) as f:
        return float(re.search(r"recording from ([\d.]+)", f.read())[1])


with open(sys.argv[1]) as f:
    armed = [
        datetime.datetime.fromisoformat(line[1:24] + "+00:00").timestamp()
        for line in f
        if "event: Armed" in line
    ]
if len(armed) < 2:
    sys.exit("no arming and disarm in the pilot's log")
qgc, sim = started(sys.argv[2]), started(sys.argv[3])
start = max(armed[0] - 3, qgc, sim)
print(f"{start - qgc:.2f} {start - sim:.2f} {armed[-1] + 5 - start:.2f}")
