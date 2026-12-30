# Autotune a copter from QGC

The flight controller can tune a copter's rate and angle loops in flight: the copter design
search (`StagePlan::copter_design_search`) fits each axis, designs its gains, then checks them
on steps ([autotune design](../architecture/autotune.md#autotune)). This guide starts that run
from QGroundControl, follows it, and keeps or drops the result. The same run without a ground
station is `just fly-autotune`.

It covers the RealFlight QuadCopterX, flown from the link by `copter-companion-realflight`.

## What you need

- RealFlight with the QuadCopterX loaded and RealFlight Link on
  ([setup](../../crates/lapwing-sitl-realflight/README.md#setup)).
- QGroundControl on the same machine as the bridge, or reachable over UDP
  ([pilot options](../../crates/lapwing-pilot/README.md#options)).
- Room to hover: the angle steps tilt the copter 5° at a time and it drifts about a meter
  while they run. The run fails a stage past 35° of tilt, 4 rad/s, or 3 m of sink
  (`Envelope::default`). Calm wind.

## Set up QGC once

1. Copy
   [`crates/lapwing-bridge/qgc/AutotuneActions.json`](../../crates/lapwing-bridge/qgc/AutotuneActions.json)
   into QGC's `MavlinkActions` folder. On a desktop that is
   `Documents/QGroundControl/MavlinkActions`; QGC shows the folder it reads under Application
   Settings → Fly View → MAVLink Actions.
2. In that same box, set **Fly View Actions** to `AutotuneActions.json`.
3. Under Application Settings → Fly View → Virtual Joystick, turn on **Virtual Joystick**.

The Fly view now has an **Actions** button (the tool strip's hamburger) holding **Autotune
start** and **Autotune stop / revert**. Each sends `MAV_CMD_DO_AUTOTUNE_ENABLE` once: the file sends
param1 1 to start, 0 to stop. QGC's own autotune page is PX4's only, which is why the actions file is needed.

## Fly

Start the flight controller and the bridge, each in its own terminal, then open QGC:

```bash
just fly-companion   # the QuadCopterX in RealFlight, flown from the link
just bridge          # link ⇄ MAVLink for QGC on UDP 14550
```

1. **Arm and take off** on the virtual joystick. The bridge reads its throttle as a climb
   rate (`--throttle climb`, the default): released, the stick centers and the copter holds
   its height; push it up to climb (up to 2.5 m/s), down to sink (up to 1.5 m/s). On the
   ground the motors idle until the stick goes up past the deadzone. Leave **Auto-Center
   Throttle** on, its default.
2. **Hover** a few meters up, sticks still.
3. **Start:** Actions → **Autotune start**. The flight controller holds the copter where it is
   for the whole run, whatever the throttle stick says, and QGC shows **AutoTune: started, 9
   stages**.
4. **Follow it** in QGC's messages (the bell, top right). QGC speaks the `NOTICE` lines.
5. **Let it finish:** 3 to 5 minutes: the design search took 202–280 s on the in-repo sim
   ([#296](https://github.com/wboayue/lapwing/issues/296)) and 288 s on the RealFlight QuadCopterX
   ([#703](https://github.com/wboayue/lapwing/pull/703)). On a board, give a copter whose motors
   take over 10 ms to spool up (the Quail X4's 10-inch props take 60) about 1.5 minutes more: each of
   its four fits excites the axis 5 s longer and computes for about 16 s, and a refit adds
   another 21 s (computed from the board's timing, not timed in flight). **AutoTune: complete: keep,
   or stop to revert** ends it; the tuned gains fly from then on. The copter keeps holding
   where it is, whatever the throttle stick says, as ArduPilot's AUTOTUNE mode does, until you
   take it back.
6. **Take it back:** nudge the roll or pitch stick (past 5%); the sticks fly it again at once,
   holding its height with the throttle centered.
7. **Land:** hold the throttle stick down until the motors idle, about 1.5 s after the
   copter touches down. Let go sooner and it holds its height on the ground at hover thrust;
   push the stick down again to idle it. Then disarm.

## Reading the messages

Each line starts with `AutoTune:`, as ArduPilot's do. A run reads like this:

| Message | Means | Severity |
|---|---|---|
| `started, 9 stages` | The run started where the copter is | NOTICE |
| `1/9 roll rate` | A stage started: its loop, and which stage of how many | INFO |
| `roll rate fitted P0.620 I0.310 D0.0100` | A stage committed its loop's gains: `fitted` designed from the fit, `tuned` found by the step search, `tested` measured only, `kept` no better gains found | NOTICE |
| `pitch rate P0.620 I0.310 D0.0100 pass` | A search flew a pair of steps on these gains, and they met (`pass`) or missed (`fail`) its target | INFO |
| `yaw rate lowered P… I… D…` | A search's start gains wouldn't settle, so it lowered them | INFO |
| `pitch rate unsettled, fitting again` | A design's gains didn't hold the copter still; it fits again | INFO |
| `complete: keep, or stop to revert` | Every stage committed; the tuned gains fly | NOTICE |
| `roll failed: tilt` | A stage failed and the run ended (below) | ERROR, a pop-up |
| `reverted to the start gains` | The gains from before the run are back | NOTICE |
| `nothing to stop` | A stop found no run to undo | INFO |

The stages run roll rate, pitch rate, roll, pitch (designed), then yaw rate, roll rate, pitch
rate, roll, pitch (searched). The flight controller's terminal logs more: each probe, each
stage's step metrics, and at completion the tuned gains as an airframe snippet.

## Keep or drop the result

The tuned gains fly once the run completes, and stay until the flight controller restarts.
Nothing is saved on the flight controller.

- **Keep them:** copy the snippet the flight controller printed at completion into the
  airframe (`airframes::quadcopter_x()` in `lapwing-sitl-realflight`), citing the
  flight, as the [tuning guides](README.md) say. QGC's Parameters page shows them meanwhile,
  and can save them to a file.
- **Drop them:** Actions → **Autotune stop / revert**, in the air or after landing. QGC shows
  **AutoTune: reverted to the start gains**.

## Stopping early

- **Autotune stop / revert** mid-run puts back the gains from before the run and hands the
  copter back to the sticks.
- **Moving the roll or pitch stick** past 5% of full deflection does the same: the pilot takes over,
  as in PX4. The sticks fly the copter again at once; with the bridge's `--throttle thrust`,
  so does the throttle stick's thrust. After a run ends, the same nudge only takes the copter
  back: the gains it ended on stay.
- **Disarming** before completion reverts the run too.
- **A failed stage** ends the run, and the copter keeps holding on the stages already kept
  until you take it back.
- **Losing the link** doesn't stop the run: the hold keeps the copter where it was, and the
  flight controller's failsafe keeps holding if the link stays quiet.

## Troubleshooting

| QGC shows | Why | Do |
|---|---|---|
| `AutoTune: not started: disarmed` | The start came before the copter armed | Arm and take off first |
| `AutoTune: already running` | A run is in progress | Wait for it, or stop it |
| A stage failed: `tilt`, `rate`, or `sank` | The copter left the envelope: the gains under test flew too hard, or wind or a bump moved it | Check the wind, hover higher, start again; the stages already kept stay |
| A stage failed: `not settled` | The copter wouldn't hold still long enough between probes | Calmer air; if the copter drifts or rocks in a plain hover, fix that first |
| A roll or pitch rate search ends `kept`, or `not settled` right after one | The axis can be too weak for how slowly its motors spin up. A slow result can still read `tuned`: only the flight controller's log has its rise | Bring mass inboard, or fit faster motors |
| A stage failed: `host stalled` or `host fault` | The simulator froze or lost the vehicle for too long | Check RealFlight's frame rate and the link |
| "command failed" from QGC | No report answered within 1 s: the flight controller isn't running `copter-companion-realflight`, or the link is down | Check the flight controller's terminal |
| `reverted to the start gains` right after `started` | A roll or pitch stick sat more than 5% off center, measured from center: a transmitter's trim counts | Center the sticks and their trims, start again |
| `Autotune start` unsupported | The bridge runs as a VTOL (`--vehicle-type`) | Only a copter autotunes from QGC for now |
