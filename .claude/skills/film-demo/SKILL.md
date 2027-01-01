---
name: film-demo
description: Film a lapwing demo flight in RealFlight or X-Plane, with or without QGC beside it, and cut it for YouTube. Use to re-record the aerobatics, QGC mission, or X-Plane mission video after a change, or to film a new demo.
---

# Film a demo

Follow [flight-check](../flight-check/SKILL.md) first. Run from the repo root, a new `<dir>` for
each take, in `sandbox/` (an aerobatics take is about 1.6 GB):

```bash
.claude/skills/film-demo/film.sh aerobatics <dir>      # no one at the Mac
.claude/skills/film-demo/film.sh qgc <dir>             # someone uploads the plan, arms, and starts it in QGC
.claude/skills/film-demo/film.sh qgc-http <dir>        # no one: the plan goes over HTTP, QGC watches
.claude/skills/film-demo/film.sh xplane <dir>          # no one, but only on the maintainer's go: it replaces X-Plane's open flight
.claude/skills/film-demo/film.sh cut-qgc <dir>         # cut an earlier take again (or cut-aerobatics, cut-xplane)
```

Each takes `--captions srt|burn` after `<dir>`; without it, no captions:

- **`srt`** writes `<dir>/demo.en.srt`, to upload with the video (YouTube Studio → Subtitles →
  Upload file → With timing). Viewers turn it on, and it can be fixed without a new upload.
- **`burn`** writes it too, and draws it into `demo.mp4`, always shown: a change needs a new upload
  and so a new link. Don't upload the `.srt` as well, or both show.

`captions.py` times them from the take's own recording and reads speeds, heights, and maneuvers from
the copy of the script or plan the take keeps. A take with no copy is captioned from today's file,
which may have changed since: only a different count of maneuvers or items fails. To reword them,
film or cut with `srt`, edit `demo.en.srt`, then `cut-… --captions burn`: an existing file is kept.
Delete it for a new one.

`--sound`, for the aerobatics and X-Plane, puts the motors in the cut, alone or beside `--captions`. Without
it the cut is silent; cutting again with it needs a take filmed with it.

- **X-Plane** only needs its sound on (the script stops if it's off). The next two are RealFlight's.
- **Before:** in RealFlight's sound settings, sound on (the script stops if it's off) and airport
  sounds off (birds and insects cover the motors).
- **During the take** the script unmutes Windows if it was muted, and mutes it again after: the Mac's
  speakers may play it. Killed with `kill -9`, it leaves Windows unmuted.
- **Recorded:** the simulator's sound only, for RealFlight the whole VM's, Windows' own notifications included, as `sound.wav`. The cut
  raises its level. The terminal needs macOS's permission to record system audio.
- **After:** listen to `demo.mp4` through; `sheet.png` can't show sound.

Each sets the field and model, flies, records, and leaves `<dir>/demo.mp4` and `<dir>/sheet.png`, a
frame every 10 s. It needs the realflight-skills plugin (RealFlight only), `ffmpeg`, Xcode's `swiftc`, and the
terminal allowed under System Settings → Privacy & Security → Screen Recording.

| Video | Flight | Cut |
|---|---|---|
| [Aerobatics](https://youtu.be/7p90x5_TLRo) | `aerobatics`: `flights/explora_aerobatics.csv`, Flight School, calm, chase camera | From 3 s in to the end, 2560×1440, 60 fps |
| [QGC mission](https://youtu.be/UltAXRNpfnY) | `qgc-http`: `flights/explora_circuit.plan`, Eli Field, calm | 3 s before arming to 5 s after the disarm, 1920×1080, 30 fps, RealFlight inset upper right |
| X-Plane mission (not published yet) | `xplane`: `flights/alia_vegas_circuit.plan`, KLAS, calm, chase camera | 3 s before arming to 5 s after the disarm, 2560×1440, 60 fps, QGC inset upper right |

- **Window:** the screen unlocked, and RealFlight's window visible at 1329×806 points, the size the
  crop is for. Visible, it flies below 250 Hz: take measurements from a minimized run.
- **X-Plane's window:** 1281×753 points, titled "X-Plane Personal Edition". The cut
  leaves out the top strip, where X-Plane draws its menu bar. `xplane.py` loads the Alia, sets the chase
  view, and hides the mouse yoke's white box for the take. Killed with `kill -9`, the script leaves
  the box hidden until `xplane.py overlay 0.25 0.75` or X-Plane restarts.
- **Moved windows:** the recorder follows a window that moves. Don't resize one during a take: X-Plane's then won't cut.
- **Field:** Flight School for the chase camera. The camera keys (F1 fixed, F2 nose, F3 chase) do
  nothing at Eli Field, and are refused once a flight program is connected. The QGC plan's
  coordinates are Eli Field's.
- **Floor:** `watch_run --floor-m` is height above the start, not sea level (Flight School is 1187 m up).
- **Sound:** none for the QGC videos: Eli Field's fixed camera leaves the motors faint.
- **Two windows:** start the recorders several seconds apart. Started together, both stop with
  SCStream error -3805; stopping one can stop the other.
- **QGC:** quit it before each take, as the script leaves it open; it opens it once the pilot runs
  ([why](../flight-check/link-setups.md)). For `qgc`, when the operator says the plan is uploaded and its route
  drawn, `touch <dir>/uploaded`: recording waits for that, because the file picker shows personal
  file names. Once it prints "Recording", they arm, then pick "Mission start" from **Actions** at
  once: any disarm ends the take.
- **`qgc-http`** and **`xplane`** aren't flights started from QGC: say so in the video's description (`--captions` says it on screen).
- **Before publishing:** look over `sheet.png` and read `demo.en.srt`, then have the maintainer watch the video and upload it.
- **After:** put the link, the script or plan, and a caption in the root README, and the new link in
  the table above.
