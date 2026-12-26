# The ARK FPV fits a noisy autotune window in 26 s on soft doubles, 1.8 s with the FPU

Measured 2026-12-25 on the ARK FPV (STM32H743, Cortex-M7) for #306, with a throwaway build that
timed each piece of the copter autotune's fit and design with the DWT cycle counter in `init`,
before anything else ran.

## Conditions

- 400 MHz system clock (`SYS_CLOCK_HZ`), I-cache on, D-cache off, interrupts off (RTIC `init`).
- Release build of `main` as of #973 (`bc61681d`), soft-float `f64` (no `target-cpu`), and the
  same build with `-C target-cpu=cortex-m7`, which lets the M7's double-precision FPU run the
  integrated fit's `f64` sums.
- A synthetic noisy window: a ±0.1 square-wave moment at about 1 Hz with 0.01 of uniform
  noise, felt two ticks on through a 0.875 pole, integrated at 50 rad/s² per unit moment, and
  read with 0.05 rad/s of uniform gyro noise. The least squares leaves 0.0186 rad/s on it,
  past the 0.017 that sends a window to the integrated fit, so every piece below runs the way a
  noisy window runs it. 2,000 ticks (8 s at 250 Hz) unless noted.
- The DWT counter is 32 bits: at 400 MHz it wraps every 10.7 s, so the integrated fit's
  soft-double total is derived from one gain pass times the passes it runs, not read.

## Result

| Work | Soft double | `target-cpu=cortex-m7` |
|---|---|---|
| least squares, 750 ticks (whole window at once) | 12.1 ms | 11.6 ms |
| least squares, 2,000 ticks (whole window at once) | 32.5 ms | 31.0 ms |
| one lag through the window (2,000 ticks) | 0.09 ms | 0.09 ms |
| one delay's gain fit (2,000 ticks) | 10.14 ms | 0.70 ms |
| integrated fit (2,604 gain fits) | about 26 s (derived) | 1.83 s |
| `design_rate` | 6.2 ms | 1.6 ms |
| `design_angle_p` | 86.9 ms | 24.6 ms |
| disarmed worst tick | 1,117 µs | 984 µs |

A desktop (release) runs the same integrated fit in about 12 ms.

### Raw readings

The throwaway build reported each piece as an estimate part's row of
`just fc-diag stages --serial <port> --json`, the cycle count put in two fields:
`mean_run_us` is cycles / 400 (µs at 400 MHz), and `in_worst_tick_us` is cycles / 1,000
(thousands of cycles, kept for the wrap). The table above is `mean_run_us`.

| Piece | Soft double `in_worst_tick_us` (k cycles) | Soft double `mean_run_us` | `target-cpu=cortex-m7` `mean_run_us` |
|---|---|---|---|
| `fit_recorded`, 750 ticks | 4,858 | 12,145.86 | 11,579.36 |
| `fit_recorded`, 2,000 ticks | 13,019 | 32,549.87 | 31,017.32 |
| `lag_through` | 37 | 92.69 | 92.65 |
| one `fit_gain` | 4,056 | 10,140.37 | 696.97 |
| `fit_integrated` | 2,003,312 | 5,008,282 (wrapped) | 1,829,353 |
| `design_rate` | 2,485 | 6,214.12 | 1,595.52 |
| `design_angle_p` | 34,753 | 86,882.61 | 24,638.68 |
| disarmed worst tick (µs) | 1,117 | | 984 |

The soft-double `fit_integrated` reading wrapped: its true time is about 2,604 gain fits ×
10.14 ms ≈ 26.4 s, as the table above gives. The `target-cpu=cortex-m7` run's
`in_worst_tick_us` column wasn't captured.

## What follows

The per-tick and per-row costs below are derived from these timings of `main`'s batch fits
(each whole fit's time over the rows it ran), not measured on the shipped stepper, which runs
the same arithmetic a row at a time.

- The least squares costs about 15.5 µs a tick, `f32` with or without the FPU flag: fed a tick
  at a time as the window records it, it fits in the tick; at once it overruns the 4 ms loop
  eight times over.
- A gain fit row (one tick through one delay's `f64` sums) costs about 0.35 µs with the FPU,
  5 µs without. A noisy 8 s window runs about 5.5 million rows (lags and gains). Armed, the
  loop's longest tick read 2,051, 2,111, and 2,289 µs on the bench (the ark-fpv README's bench
  check 12, #942), so about 1.7 ms of each 4 ms tick is idle at its peak. Giving the fit
  about 0.5 ms of that, 1,400 rows a tick with the FPU, keeps over 1 ms of margin and fits the
  window in about 16 s, near the 15 s a noisy axis can take. On soft doubles the same slice
  would take about 4 minutes.
- `design_angle_p` walks the frequency grid 18 times, about 1.4 ms each with the FPU on this
  synthetic model (24.6 ms over 18). A walk's cost varies with the model: it stops at the
  first crossover it finds, and a model with no crossing walks the whole grid. One walk per
  update keeps it inside the tick's headroom where the whole design (24.6 ms) can't.
