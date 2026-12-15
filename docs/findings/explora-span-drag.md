# The eXplora's drag along the span rises from 0.14/s at 1 m/s to 0.26/s at 3 m/s

**Measured:** 2026-12-09, RealFlight, eXplora VTOL, Eli Field, calm,
`flights/explora_span_drag.csv` (40 m legs along the span at 1, 2, and 3 m/s, both ways) and
`flights/explora_legs.csv` runs 1–2, `tailsitter-auto-realflight --record`; and #399's
back-ramp runs (3 m/s span legs, one way). **Data:** #616.

The push along the span per unit of air speed, f/v (`view_force_y_mps2` over the air's speed
along the hover view's `y`), 0.2 s means in a hover (view tilt < 20°, under 0.5 m/s across
the belly):

| Air speed along the span | +y (east, belly north) | −y |
|---|---|---|
| 0.8–1.6 m/s | 0.143/s | 0.140/s |
| 1.8–2.8 m/s | 0.203/s | 0.203/s |
| 2.9–3.6 m/s | 0.261/s | 0.261/s |

- **Neither linear nor bluff alone.** Over the span-drag run, f = −(k|V| + μ)v with
  k 0.057/m and μ 0.086/s fits R² 0.988 (residual 0.034 m/s²), against 0.949 for μ alone
  (0.216/s) and 0.972 for k alone (0.091/m). The legs runs, mostly at 3 m/s, give 0.249/s
  linear.
- **Symmetric:** both ways along the span read the same within 0.003/s.
- At a 3 m/s leg the drag is 0.77–0.81 m/s²; `explora_vtol`'s 0.24/s, on the leg speed less
  the 0.3 m/s hold band, feeds forward 0.65.

**So:** the span coefficient isn't what carried 3 m/s span legs 1.8 m past their waypoint: the
leg back, to the script's last waypoint and so flown to a stop, overshoots 0.04 m, and on
`lapwing-sim` with the span drag scaled to these values, span coefficients from 0 to
0.45/s all overshoot under 0.2 m (#616). The sim eXplora's span drag (bluff, 0.56/m) is 6× this
at 3 m/s.
