Part of the [architecture overview](../../architecture.md).

## Verification

Flight logic is verified in three tiers. The first proves the code; the other two confirm that
what was proved holds on a richer plant and on real hardware. The rules are in AGENTS.md
(**Testing**, **Simulators and flight checks**); this is why they are shaped so.

| Tier | What it shows | Runs | Who |
|---|---|---|---|
| **Automated** | Core flight logic, on unit tests and the deterministic in-repo sim (behaviors still shown only by flights: [#821](https://github.com/wboayue/lapwing/issues/821)) | `cargo test` on every PR, in CI | CI |
| **RealFlight suite** | Scripted flights per airframe hold their pass bands on a plant with effects the sim leaves out | PRs that change flight behavior (the flights that cover the change), settings that depend on a sim gap, releases | an agent, while RealFlight and its bridge proxy are up; else the maintainer |
| **Board suite** | The board, its sensors, and its outputs work as the firmware assumes | Firmware and driver changes, before any flight on hardware | whoever has the board |

### Automated: the proof

Core flight logic (estimation, controllers, guidance, stabilizers, mixers, commanders,
failsafes, transitions) is verified by unit tests beside the code and closed-loop flights on
`lapwing-sim` in its `tests/`. The sim is deterministic and lockstep, so a test reruns to
the same numbers and a failure reproduces on any machine; a simulator flight reproduces
nothing exactly. A behavior the sim can't show yet stays `#[ignore]`d with its issue, or its gap
is listed in **Limits**.

### Keeping the sim trustworthy

The sim is held to the flight code's standard:

- **Deterministic.** Fixed `dt`, seeded noise, no wall clock or thread timing
  (`lapwing-sim/tests/determinism.rs`), so a flaky test points at a bug, not at luck.
- **Physics tested on its own.** The models pass the conformance scenarios and unit tests of
  their physics (motors, surfaces, aero bounded at any angle of attack), so a closed-loop
  failure points at the flight code, not the plant.
- **Bounded on extreme commands.** NaN and out-of-range actuator commands saturate or center,
  so a flight-code bug shows as a failed band, not a crashed harness.
- **Grown from evidence.** When RealFlight or the board shows an effect the sim leaves out and
  flight logic depends on it, the effect is fitted to the measured data, the data goes in
  [`docs/findings/`](../findings/README.md), and the test that needed it lands with it (the
  eXplora's wash pitch moment, for one). Tests sweep perturbations, so methods pass on a family
  of plants, not one ([sim design](simulators.md#in-repo-simulator)).
- **Gaps written down.** The sim README's **Limits** lists what it leaves out, so the RealFlight
  suite knows what only it can show.

### RealFlight suite: confirmation

RealFlight's models carry effects the sim leaves out (its **Limits**: ground effect,
blade-element props, battery sag, takeoff) and come from a separate physics engine. The suite
flies each airframe's scripts from `flights/` under `watch_run` and judges each run against
bands, as a report and an exit status
([#819](https://github.com/wboayue/lapwing/issues/819), planned; until then the
[flight-check skill](../../.claude/skills/flight-check/SKILL.md) picks the flights). It isn't
in CI: RealFlight needs a Windows host and isn't deterministic. A suite failure is reproduced
on the sim before it's fixed; one the sim can't reproduce is a sim gap.

### Board suite: hardware

`just board-check` (`fc_diag board-check`) runs from the host over the link: the board alive and
on time, the link decoding frames larger than a USB packet and surviving a reconnect, each sensor
present, at its rate, and plausible at rest, and the estimate oriented right (guided tilts and a
turn). RC, the outputs with props off, and battery voltage wait on their drivers (#134, #135,
#137); each driver adds its check when it lands, and the
[bench checks](../../firmware/ark-fpv/README.md#verification) cover what the suite doesn't. Bands cite a datasheet or the part's
[spec sheet](../hardware/README.md). The firmware only answers diagnostics; the host judges.

### Rejected

- **RealFlight or X-Plane as the proof.** Not deterministic, not in CI, and a run takes the
  maintainer's simulator: a regression would surface only when someone flies.
- **Hardware-in-the-loop as the proof.** HIL
  ([simulators](simulators.md#hardware-in-the-loop)) checks the firmware's wiring and timing
  against RealFlight; it confirms, like the RealFlight suite, and rests on the same plant.
- **Fitting a whole plant to one RealFlight model**
  ([#365](https://github.com/wboayue/lapwing/issues/365)):
  [sim design](simulators.md#in-repo-simulator).
