# Tuning guides

How to tune an airframe on Lapwing. Each guide covers:

- the order to tune in;
- each knob and its param;
- the symptoms that point to it;
- what to read in a recording;
- a worked example on a reference airframe.

| Guide | Airframe type | Reference airframe |
|---|---|---|
| [Tailsitter](tailsitter.md) | Two-motor, two-elevon tailsitter (`TailsitterGuidance` + `TailsitterStabilizer`) | RealFlight eXplora VTOL (`airframes::explora_vtol()`) |
| [Copter initial gains](copter-initial-gains.md) | An X quad's first gains from its bench measurements, before it flies (`initial_gains`) | Quail X4 on its computed parts (`airframes/quail-x4.json`; weighed and flown: [#994](https://github.com/wboayue/lapwing/issues/994)) |
| [Quadplane](quadplane.md) | Lift+cruise VTOL: four lift rotors, a pusher, and plane surfaces (`QuadPlaneGuidance` + `QuadPlaneStabilizer`) | Simulator quadplane (`lapwing_sim::airframes::quadplane()`) |

Each guide quotes the reference airframe's values, but the airframe code is the authority: its
comments hold the value in use and the flight (`#n`) that set it. A tuned value lands in the
airframe with that flight cited.

The copter rate and angle loops can also be tuned automatically, by a step search from a
loop-shaping design:
`just fly-autotune` ([`docs/architecture/autotune.md`](../architecture/autotune.md#autotune)),
or from QGroundControl through the bridge ([copter-autotune-qgc.md](copter-autotune-qgc.md)). The
Quail X4's rate P and I are RealFlight's autotune's
([#959](https://github.com/wboayue/lapwing/issues/959)). Its D, 0.06, is picked by flying the
figure-eight: the step tests, in hover, don't show what D trades in fast turns. The autotune's
0.035 wobbles there at 2–7 Hz, and a hand tune's 0.0981 rings at 10 Hz
([finding](../findings/quail-x4-rate-ringing.md)).
To try a rate gain on a scripted RealFlight run, pass it to `copter-auto-realflight` as
`--param` (`STAB_RATE_RLL_P`, `STAB_RATE_PIT_P`); compare runs on the moments above 5 Hz. On the plane side,
core designs the roll and pitch loops from a fit flown in a tune hold, then checks them on
attitude steps (`PlaneAutotune` with `StagePlan::plane_design`, `PlaneTuneHold`); it meets
the plane spec on the sim. `just fly-plane-autotune` flies it in RealFlight and tuned the
eXplora's plane side ([tailsitter.md](tailsitter.md#plane-autotune)) and the Titan Cobra's
([quadplane.md](quadplane.md)); `just fly-xplane-plane-autotune` tuned the X-Plane Alia's
([quadplane.md](quadplane.md)).
