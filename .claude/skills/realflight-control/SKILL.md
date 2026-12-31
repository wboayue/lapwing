---
name: realflight-control
description: Switch RealFlight Evolution's model, flying field, wind, and turbulence from the command line, read what's loaded, and minimize or restore its window. Use before a RealFlight run that needs another airframe, field, or wind, to confirm the loaded model without asking, or to run a batch across airframes or winds unattended.
---

# RealFlight control

RealFlight Link, the SOAP API the examples fly through, only resets the aircraft and exchanges
controls for state: it reports the wind but sets nothing. RealFlight Evolution's **console** (the
`~` key) sets the rest. `realflight.py`, beside this file, types into it from the Mac and checks
the result.

It's for RealFlight Evolution on Windows in a Parallels VM on this Mac. It needs Parallels Tools
in the VM, `swift` (Xcode's command line tools), and Screen Recording allowed for the terminal.

## Commands

From the repo root:

```bash
RF=.claude/skills/realflight-control/realflight.py
$RF status                                                    # the model, field, and turbulence last saved; minimized or not
$RF set --field "Eli Field" --vehicle "Titan Cobra VTOL" --wind-kph 0 --turbulence-pct 0 --picture <scratch>/rf.png --minimize
$RF set --wind-kph 5 --wind-deg 37 --turbulence-pct 10 --picture <scratch>/rf.png --minimize
$RF minimize
$RF restore
$RF console "help windTurbulence" --picture <scratch>/rf.png  # any other console command; the answer is in the picture
```

Each prints one JSON object. Exit status: 0 done (`check` names what only the picture confirms), 1
RealFlight didn't take a setting (`wrong` names it) or the window didn't follow, 2 usage, 3
RealFlight, its VM, or its window can't be reached, 4 refused. `--vm` names the VM when it isn't `Windows 11`.

| Model | `--vehicle` |
|---|---|
| QuadCopterX | `Quadcopter X - flightaxis` |
| Quail X4 | `Quail X4` |
| eXplora | `eXplora VTOL` |
| Titan Cobra | `Titan Cobra VTOL` |

Names are exact. **Given a name it doesn't know, RealFlight prints an error in the console and
loads some other aircraft** (a Carbon Cub, once), so fly only after exit 0.

## Rules

- **No need to ask while RealFlight and its bridge proxy are up:** `status` exits 0 with
  `bridge_up` and `link_up` true. Both only say a port is listening: a RealFlight stuck on a
  dialog shows at the run's start ("Not connected" in
  [realflight.md](../flight-check/realflight.md)). That covers switching models, fields, and wind, and
  scripted flights ([flight-check](../flight-check/SKILL.md#rules)). With either down, ask the
  maintainer to start it.
- **One agent at a time:** tell the other agents before taking RealFlight, and when done.
- **Never probe the bridge's port** (`nc`, `curl`): it serves one client, and any new connection,
  even one that sends nothing, drops the one flying. `status` reads Windows' own table instead.
- **Nobody uses the VM while it types.** It stops when RealFlight loses focus, but what was typed
  by then stays.
- **Never during a run.** All but `status` refuse while a `*-realflight` example runs on this Mac
  or anything is connected to the bridge.
- **Read the picture after setting the wind.** `set` confirms the model, field, and turbulence
  from RealFlight's settings file. Wind speed and direction aren't in it: the console's answers in
  the picture are the check, or the run's `true_wind_*` columns.
- **`set` everything a run depends on**, wind and turbulence included, rather than assume what the
  last run left. `status` alone reads the file as last saved (`saved_s_ago`): someone switching
  models by hand since then doesn't show.
- **Fly minimized** ([realflight.md](../flight-check/realflight.md)): `--minimize` does it last.
  Setting anything restores the window, since the console takes keys only in front.
- **Leave it as you found it:** put wind and turbulence back to 0 after a batch, and say which
  model and field are loaded.

## What it does and doesn't know

- `windSpeed` is the setting; the wind at the aircraft is lower near the ground (5 kph read
  2 kph on the runway), as [the wind finding](../../../docs/findings/realflight-wind.md) says.
- What a turbulence percentage means in m/s isn't measured. Measure it from the run's wind
  columns before comparing it with a gust level.
- Gust and variation percentages have no console command: they're in RealFlight's settings dialog.
- The tool refuses `quit`, `exit`, `resetToDefaults`, `purgeTemporaryFiles`, `technicalSupport`,
  and `exec` (which could run any of them).
- Some `prlctl exec` calls fail before they start, so the tool tries again, except to type a
  `console` command, which could then run twice: on exit 3 look at the window first. It
  checks the console is open in a picture before typing: with it closed, letters are shortcuts
  (K kills the engine).
