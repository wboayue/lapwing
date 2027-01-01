#!/bin/bash
# usage: film.sh aerobatics|qgc|qgc-http|xplane <out dir> [--captions srt|burn] [--sound]   flies, records, and cuts the demo
#        film.sh cut-aerobatics|cut-qgc|cut-xplane <out dir> [--captions srt|burn] [--sound]    cuts an earlier recording again
# --captions srt writes <out dir>/demo.en.srt beside the cut, to upload with it; burn also draws it
# into the picture. A demo.en.srt already there is kept, edits and all.
# --sound (aerobatics and xplane) records the simulator's sound, Windows unmuted for RealFlight's,
# and puts it in the cut; cutting again with it needs a take filmed with it.
# qgc waits for someone to upload the plan in QGC (then `touch <out dir>/uploaded`), arm, and start
# it. qgc-http posts and starts the plan over HTTP, QGC only watching. So does xplane, which
# replaces X-Plane's open flight: only on the maintainer's go.
# <out dir> holds one take: a new take needs a new one.
# Exits 0 cut, 2 usage or not ready, 3 the flight didn't end in a disarm, 4 the simulator not set,
# 5 recording or cut failed.
mode=$1
case $mode in aerobatics|qgc|qgc-http|xplane|cut-aerobatics|cut-qgc|cut-xplane) ;; *) mode='' ;; esac
usage() { sed -n '2,13p' "$0" >&2; exit 2; }
[ -n "$mode" ] && [ $# -ge 2 ] || usage
dir=$2; shift 2; captions='' sound=''
while [ $# -gt 0 ]; do
  case "$1 $2" in
    '--captions srt'|'--captions burn') captions=$2; shift 2 ;;
    '--sound '*) case $mode in *aerobatics|*xplane) sound=1; shift ;; *) usage ;; esac ;;
    *) usage ;;
  esac
done
HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(git -C "$HERE" rev-parse --show-toplevel)
mkdir -p "$dir"; OUT=$(cd "$dir" && pwd); TARGET=${CARGO_TARGET_DIR:-$ROOT/target}; BIN=$TARGET/release; REC=$TARGET/recwin; RECSOUND=$TARGET/recsound
API=http://127.0.0.1:14580; HOLD=$HOME/.cache/lapwing-queue/HOLD
fail() { echo "film: $2" >&2; exit "$1"; }

# sheet <video> [rows]: a frame every 10 s, four to a row, to look over before publishing.
sheet() { ffmpeg -v error -y -i "$1" -vf "fps=1/10,scale=640:-1,tile=4x${2:-6}" -frames:v 1 "$OUT/sheet.png" && echo "look over $OUT/sheet.png"; }

# RealFlight's picture inside the Parallels window, whose borders these pixels are. They are for one
# window size: resize the window to it, or set RF_CROP=<w:h:x:y>.
rf_crop() {
  [ -n "$RF_CROP" ] && { echo "$RF_CROP"; return; }
  [ -f "$OUT/rf.rec" ] || { echo "no $OUT/rf.rec: no take here" >&2; return 1; }
  grep -q 'at 2658x1612' "$OUT/rf.rec" && { echo 2612:1346:22:146; return; }
  echo "RealFlight's window isn't 1329x806 points: set RF_CROP, then run the cut again" >&2; return 1
}

# caption aerobatics|qgc|xplane <script or plan> <cut start, s into the simulator's picture> <style>: sets `burn`, a filter
# to end the cut's chain with, empty unless the captions are burned in. Reads the take's own copy of
# the script or plan; a take without one, filmed before copies were kept, falls back to the repo's.
caption() {
  burn=''
  [ -n "$captions" ] || return
  local flown="$OUT/${2##*/}"
  if [ -e "$OUT/demo.en.srt" ]; then echo "kept $OUT/demo.en.srt: delete it for a new one"
  else
    [ -e "$flown" ] || { flown=$ROOT/$2; echo "no ${2##*/} in $OUT: captions read today's $2, which may have changed since"; }
    python3 -I "$HERE/captions.py" "$1" "$OUT" "$flown" "$3" > "$OUT/demo.en.srt.new" || { rm -f "$OUT/demo.en.srt.new"; fail 5 "no captions"; }
    mv "$OUT/demo.en.srt.new" "$OUT/demo.en.srt"; echo "captions $OUT/demo.en.srt"
  fi
  # A bare file name, as the filter needs a path's special characters escaped: ffmpeg runs in $OUT.
  [ "$captions" = burn ] && burn=",subtitles=demo.en.srt:force_style='FontName=Helvetica,BorderStyle=3,Outline=1,Shadow=0,OutlineColour=&H60000000,$4'"
}

# When a recording's first frame or sound came, s since 1970.
began() { sed -n 's/.*recording from \([0-9.]*\).*/\1/p' "$OUT/$1.rec"; }

# sound_for <rf|xp> <cut start, s into that picture>: sets ffmpeg's options for the sound beside that cut,
# `sound_in` its input and `audio` its output, the level raised to -20 LUFS, as the simulator's volume
# sets how loud it is recorded, and the loops, far louder than the rest, limited to -3 dBFS
# before the AAC encoder, which overshoots it by a dB or two.
sound_for() {
  audio=(-an) sound_in=()
  [ -n "$sound" ] || return
  [ -s "$OUT/sound.wav" ] || fail 5 "no $OUT/sound.wav: the take was filmed without --sound"
  local start level gain
  start=$(awk -v pic="$(began "$1")" -v s="$(began sound)" -v cut="$2" 'BEGIN {t = pic + cut - s; if (!pic || !s || t < 0) exit 1; printf "%.3f", t}') ||
    fail 5 "can't line the sound up with the picture"
  level=$(ffmpeg -hide_banner -nostats -ss "$start" -i "$OUT/sound.wav" -af ebur128 -f null - 2>&1 | awk '$1 == "I:" {i = $2} END {print i}')
  # Silence reads -70.
  gain=$(awk -v i="$level" 'BEGIN {if (i == "" || i < -65) exit 1; printf "%.1f", -20 - i}') || fail 5 "the sound is silent (${level:-no} LUFS)"
  echo "sound at $level LUFS, raised $gain dB"
  sound_in=(-ss "$start" -i "$OUT/sound.wav")
  audio=(-af "volume=${gain}dB,alimiter=limit=0.7:level=false" -c:a aac -b:a 192k -ar 48000)
}

cut_aerobatics() {
  local crop burn audio sound_in; crop=$(rf_crop) || exit 5
  sound_for rf 3
  [ -n "$sound" ] && audio=(-map 0:v -map 1:a "${audio[@]}" -shortest)
  caption aerobatics flights/explora_aerobatics.csv 3 "FontSize=14,MarginV=24"
  cd "$OUT" || exit 5
  ffmpeg -v error -y -ss 3 -i "$OUT/rf.mp4" "${sound_in[@]}" -vf "crop=$crop,scale=2560:-2,pad=2560:1440:0:(oh-ih)/2:black,fps=60$burn" \
    -c:v h264_videotoolbox -b:v 24M -pix_fmt yuv420p -movflags +faststart "${audio[@]}" "$OUT/demo.mp4" || fail 5 "cut failed"
  echo "cut $OUT/demo.mp4"; sheet "$OUT/demo.mp4"
}

# QGC without its title bar, RealFlight inset over the map's upper right.
cut_qgc() {
  local crop burn t q r len
  crop=$(rf_crop) || exit 5
  t=$(python3 -I "$HERE/times.py" "$OUT/pilot.log" "$OUT/qgc.rec" "$OUT/rf.rec") || exit 5
  read -r q r len <<< "$t"
  # Lower left: QGC's readings and compass fill the lower right.
  caption qgc flights/explora_circuit.plan "$r" "FontSize=13,Alignment=1,MarginL=12,MarginV=14"
  cd "$OUT" || exit 5
  ffmpeg -v error -y -ss "$q" -t "$len" -i "$OUT/qgc.mp4" -ss "$r" -t "$len" -i "$OUT/rf.mp4" -filter_complex \
    "[0:v]crop=iw:ih-64:0:64,scale=1920:1080:force_original_aspect_ratio=decrease:force_divisible_by=2,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:black,fps=30[q];[1:v]crop=$crop,scale=620:320,pad=626:326:3:3:white,fps=30[r];[q][r]overlay=1284:122$burn,format=yuv420p" \
    -an -c:v h264_videotoolbox -b:v 12M -movflags +faststart "$OUT/demo.mp4" || fail 5 "cut failed"
  echo "cut $OUT/demo.mp4"; sheet "$OUT/demo.mp4"
}

xp_size() {
  grep -q 'at 2562x1506' "$OUT/xp.rec" || fail 5 "X-Plane's window isn't 1281x753 points, the size the crop is for"
  ! grep 'window resized' "$OUT/xp.rec" >&2 || fail 5 "X-Plane's window changed size during the take"
}

# X-Plane without its title bar, the menu bar it draws below that while the pointer is near its top,
# and its rounded corners; QGC inset over the sky, upper right.
cut_xplane() {
  local burn t q x len audio sound_in
  xp_size
  t=$(python3 -I "$HERE/times.py" "$OUT/pilot.log" "$OUT/qgc.rec" "$OUT/xp.rec") || exit 5
  read -r q x len <<< "$t"
  sound_for xp "$x"
  [ -n "$sound" ] && audio=(-map 2:a "${audio[@]}" -t "$len")
  caption xplane flights/alia_vegas_circuit.plan "$x" "FontSize=14,MarginV=24"
  cd "$OUT" || exit 5
  ffmpeg -v error -y -ss "$x" -t "$len" -i "$OUT/xp.mp4" -ss "$q" -t "$len" -i "$OUT/qgc.mp4" "${sound_in[@]}" -filter_complex \
    "[0:v]crop=2414:1358:74:124,scale=2560:1440,fps=60[x];[1:v]crop=iw:ih-64:0:64,scale=760:-2,pad=iw+6:ih+6:3:3:white,fps=60[q];[x][q]overlay=W-w-28:28$burn,format=yuv420p[v]" \
    -map '[v]' "${audio[@]}" -c:v h264_videotoolbox -b:v 24M -movflags +faststart "$OUT/demo.mp4" || fail 5 "cut failed"
  echo "cut $OUT/demo.mp4"; sheet "$OUT/demo.mp4" 12
}

command -v ffmpeg >/dev/null || fail 2 "no ffmpeg"
[ "$captions" = burn ] && ! ffmpeg -hide_banner -filters 2>/dev/null | grep ' subtitles ' >/dev/null && fail 2 "this ffmpeg can't burn captions in: it has no libass"
case $mode in
  cut-aerobatics) cut_aerobatics; exit ;;
  cut-qgc) cut_qgc; exit ;;
  cut-xplane) cut_xplane; exit ;;
  aerobatics) field="Flight School"; example=tailsitter-auto-realflight; flown=flights/explora_aerobatics.csv ;;
  qgc|qgc-http) field="Eli Field"; example=tailsitter-companion-realflight; flown=flights/explora_circuit.plan type=tailsitter ;;
  xplane) example=copter-companion-xplane; flown=flights/alia_vegas_circuit.plan type=quadplane ;;
esac

# Ready to film?
if [ $mode = xplane ]; then
  sim=xplane picture=xp
  python3 -I "$HERE/xplane.py" check ${sound:+--sound} || fail 2 "X-Plane isn't ready"
else
  sim=realflight picture=rf
  RF=$(ls -t "$HOME"/.claude/plugins/cache/realflight-skills/realflight-skills/*/skills/realflight-control/scripts/realflight.py 2>/dev/null | head -1)
  [ -n "$RF" ] || fail 2 "the realflight-skills plugin isn't installed"
fi
ioreg -n Root -d1 | grep -q '"CGSSessionScreenIsLocked"=Yes' && fail 2 "the screen is locked"
[ -e "$OUT/$picture.mp4" ] || [ -e "$OUT/flight.csv" ] && fail 2 "$OUT holds a take already: name a new folder"
free() {
  pgrep -fl -- '^([^ ]*/)?([a-z0-9-]+-(realflight|xplane)|lapwing-pilot)( |$)' && fail 2 "a flight program is running"
  [ $mode != aerobatics ] && pgrep -x QGroundControl >/dev/null && fail 2 "quit QGC: it opens after the pilot"
  [ -e "$HOLD" ] && fail 2 "$HOLD exists: another flight holds the build queue"
}
free

"$ROOT/.claude/skills/build-issue/heavy.sh" cargo build --release --manifest-path "$ROOT/Cargo.toml" \
  -p lapwing-sitl-$sim -p lapwing-pilot -p lapwing-tools --example $example --bin lapwing-pilot --bin watch_run || fail 2 "build failed"
[ "$REC" -nt "$HERE/recwin.swift" ] || swiftc -O -suppress-warnings "$HERE/recwin.swift" -o "$REC" || fail 2 "recorder build failed"
[ -z "$sound" ] || [ "$RECSOUND" -nt "$HERE/recsound.swift" ] || swiftc -O "$HERE/recsound.swift" -o "$RECSOUND" || fail 2 "sound recorder build failed"

# The build may have queued for long: look again, and take the hold only if nobody has.
free
mkdir -p "$(dirname "$HOLD")"
(set -C; echo "film-demo $$ $OUT" > "$HOLD") 2>/dev/null || fail 2 "$HOLD was just taken"
# From here, whatever happens, stop what this script started. QGC stays open.
held=1 flight='' pilot='' watcher='' recorder='' picturing='' qgc='' hearing='' muted='' overlay=''
stop() { [ -n "$1" ] && kill "-${2:-TERM}" "$1" 2>/dev/null && wait "$1"; }
# Lets other sessions' builds start again.
release() { [ -n "$held" ] && rm -f "$HOLD"; held=''; }
# Mutes Windows again if this script unmuted it, and puts X-Plane's overlay back.
restore() {
  [ "$muted" = 1 ] && { python3 -I "$HERE/winsound.py" "$RF" mute >/dev/null || echo "film: Windows is still unmuted" >&2; }
  muted=''
  # Two values, unquoted to pass as two arguments.
  [ -n "$overlay" ] && { python3 -I "$HERE/xplane.py" overlay $overlay >/dev/null || echo "film: X-Plane's mouse yoke box is still hidden" >&2; }
  overlay=''
}
trap 'stop "$watcher"; stop "$flight"; stop "$pilot"; stop "$recorder" INT; stop "$qgc" INT; stop "$picturing" INT; stop "$hearing" INT; restore; release' EXIT
trap 'exit 130' INT TERM
rm -f "$OUT"/{rf,xp,qgc}.rec "$OUT/uploaded"
caffeinate -d -w $$ &
# Builds already running finish first: they would slow the flight.
for _ in $(seq 120); do pgrep -x 'rustc|cargo|cargo-mutants' >/dev/null || break; sleep 5; done

if [ $mode = xplane ]; then
  python3 -I "$HERE/xplane.py" load "$ROOT/$flown" || fail 4 "X-Plane not set"
  overlay=$(python3 -I "$HERE/xplane.py" overlay 0 0) || fail 4 "the mouse yoke's box isn't hidden"
  vm=$(pgrep -x X-Plane); [[ $vm =~ ^[0-9]+$ ]] || fail 4 "not one X-Plane running"
  app=X-Plane window="X-Plane Personal Edition"
else
  app=Parallels window="Windows 11"
  python3 -I "$RF" set --field "$field" --vehicle "eXplora VTOL" --wind-kph 0 --turbulence-pct 0 --picture "$OUT/setup.png" || fail 4 "RealFlight not set"
  sleep 2
  if [ -n "$sound" ]; then
    was=$(python3 -I "$HERE/winsound.py" "$RF" read) || fail 4 "can't read Windows' sound"
    read -r was_muted rf_sound airport <<< "$was"
    [ "$rf_sound" = Yes ] || fail 4 "RealFlight's sound is off: turn it on in its settings"
    [ "$airport" = No ] || echo "RealFlight's airport sounds are on: birds and insects cover the motors"
    vm=$(pgrep -x prl_vm_app); [[ $vm =~ ^[0-9]+$ ]] || fail 4 "not one Parallels VM running"
  fi
fi

# record <app> <window title> <name>: sets `recorder`, once frames arrive.
record() {
  "$REC" "$1" "$2" "$OUT/$3.mp4" > "$OUT/$3.rec" 2>&1 & recorder=$!
  for _ in 1 2 3 4 5 6 7 8 9 10; do grep -q 'recording from' "$OUT/$3.rec" && return; sleep 1; done
  cat "$OUT/$3.rec" >&2; fail 5 "no frames from $1"
}
# Before the picture, so that the cut can't start ahead of it.
hear() {
  [ -n "$sound" ] || return
  "$RECSOUND" "$vm" "$OUT/sound.wav" 2> "$OUT/sound.rec" & hearing=$!
  for _ in 1 2 3 4 5; do grep -q 'recording from' "$OUT/sound.rec" && return; sleep 1; done
  cat "$OUT/sound.rec" >&2; fail 5 "no sound from the simulator"
}
# In the background, so that a signal to this script stops the flight at once.
watch() {
  "$BIN/watch_run" --pid "$flight" --csv "$OUT/flight.csv" --json "$@" > "$OUT/watch.json" & watcher=$!
  wait "$watcher"; watcher=''; cat "$OUT/watch.json"
}

cd "$ROOT" || exit 2
# What this take flies, for its captions however the repo's changes later.
cp "$flown" "$OUT/" || fail 2 "no flight to film"
if [ $mode = aerobatics ]; then
  python3 -I "$HERE/keys.py" "$RF" 72 || fail 4 "chase camera not set"
  if [ -n "$sound" ]; then
    muted=$was_muted; python3 -I "$HERE/winsound.py" "$RF" unmute >/dev/null || fail 4 "can't unmute Windows"
  fi
  hear
  record "$app" "$window" $picture; picturing=$recorder; recorder=''
  RUST_LOG=info "$BIN/examples/$example" "$OUT/explora_aerobatics.csv" --end land --record "$OUT/flight.csv" > "$OUT/flight.log" 2>&1 & flight=$!
  watch --floor-m 20 --radius-m 500 --timeout-s 330
else
  RUST_LOG=info "$BIN/examples/$example" --record "$OUT/flight.csv" > "$OUT/flight.log" 2>&1 & flight=$!
  origin=()
  if [ $mode = xplane ]; then
    # Where the flight connected, for QGC's map to match X-Plane.
    for _ in $(seq 20); do at=$(grep -oE -m1 'origin [-0-9.,]+' "$OUT/flight.log") && break; sleep 1; done
    [ -n "$at" ] || fail 3 "the flight logged no origin"
    origin=("--origin=${at#origin }")
  fi
  RUST_LOG=info "$BIN/lapwing-pilot" --vehicle-type $type "${origin[@]}" --json > "$OUT/pilot.events" 2> "$OUT/pilot.log" & pilot=$!
  for _ in $(seq 30); do curl -s -m 1 $API/status | grep -q '"position":{' && break; sleep 1; done
  curl -s -m 1 $API/status | grep -q '"position":{' || fail 3 "the pilot has no position from the flight"
  if [ $mode != qgc ]; then
    curl -sf --data-binary "@$OUT/${flown##*/}" $API/mission || fail 3 "the plan was refused"
    echo; open -a QGroundControl; sleep 25
  else
    open -a QGroundControl
    echo "In QGC, upload $OUT/explora_circuit.plan and check Fly view draws its route. Then: touch $OUT/uploaded"
    for _ in $(seq 900); do [ -e "$OUT/uploaded" ] && break; sleep 1; done
    [ -e "$OUT/uploaded" ] || fail 3 "no upload in 15 min"
  fi
  # One after the other: recorders started together stop each other.
  hear
  record "$app" "$window" $picture; picturing=$recorder; recorder=''; sleep 5
  [ $mode != xplane ] || xp_size
  record QGroundControl "" qgc; qgc=$recorder; recorder=''
  if [ $mode != qgc ]; then
    sleep 3; curl -sf -X POST $API/mission/start || fail 3 "the mission was refused"; echo
  else
    echo "Recording. Arm, then Actions > \"Mission start\" at once."
  fi
  if [ $mode = xplane ]; then watch --floor-m 100 --radius-m 9000 --timeout-s 900; else watch --radius-m 600 --timeout-s 600; fi
fi
sleep 6
stop "$qgc" INT; qgc=''; stop "$picturing" INT; picturing=''
if [ -n "$hearing" ]; then
  stop "$hearing" INT || echo "film: the sound has gaps, check it against the picture: $(tail -1 "$OUT/sound.rec")" >&2
  hearing=''
fi
# The pilot too, before the hold goes: another session's take won't start beside one.
stop "$pilot"; pilot=''
restore; release
python3 -I - "$OUT/watch.json" <<'P' || fail 3 "the flight didn't take off, land, and disarm: see $OUT/watch.json"
import json, sys
r = json.load(open(sys.argv[1]))
sys.exit(r["outcome"] != "disarmed" or r["max_height_m"] < 10)
P
case $mode in aerobatics) cut_aerobatics ;; xplane) cut_xplane ;; *) cut_qgc ;; esac
