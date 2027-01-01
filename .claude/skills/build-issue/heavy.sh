#!/bin/bash
# heavy.sh <command...>: runs at most two heavy jobs at a time across every session on this machine,
# and starts none while ~/.cache/lapwing-queue/HOLD exists (a simulator is flying).
# Slot 1 starts under load 12, slot 2 (heavy2.lock) under load 8. Never nest it.
# Exits with the command's status, but 76 for its 75, which lockf uses for a taken slot.
[ $# -gt 0 ] || { echo "usage: heavy.sh <command...>" >&2; exit 2; }
export HEAVY_D="$HOME/.cache/lapwing-queue" CARGO_BUILD_JOBS=4
mkdir -p "$HEAVY_D" || exit 1
RUN='
while [ -e "$HEAVY_D/HOLD" ] || [ "$(sysctl -n vm.loadavg | awk -v m="$HEAVY_MAX" "{print (\$2 >= m)}")" = 1 ]; do sleep 5; done
"$@"; s=$?; [ $s -eq 75 ] && s=76; exit $s'
while :; do
  for slot in "heavy.lock 12" "heavy2.lock 8"; do
    HEAVY_MAX=${slot#* } /usr/bin/lockf -s -t 0 -k "$HEAVY_D/${slot% *}" /bin/bash -c "$RUN" heavy "$@"
    s=$?; [ $s -ne 75 ] && exit $s
  done
  sleep 3
done
