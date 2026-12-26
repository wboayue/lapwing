# A prop's yaw torque per thrust is 0.0618 × its diameter at the median, 0.0430–0.0910 across props

**Measured:** 2026-12-26, from the UIUC Propeller Data Site (J. B. Brandt, R. W. Deters,
G. K. Ananda, M. S. Selig, volumes 1–4), static tests. **Data:** the 94 props below. **Issue:**
[#995](https://github.com/wboayue/lapwing/issues/995).

A prop's drag torque over its thrust is `Q / T = (CP / (2π · CT)) · D`, from the static test's
power and thrust coefficients: `T = CT ρ n² D⁴` and `P = 2π n Q = CP ρ n³ D⁵`. So
`k = CP / (2π · CT)` is the yaw torque per thrust per meter of prop diameter, the same for any
size of a given shape.

- **Files:** all 262 static-test files (`*_static_*.txt`) of volumes 1–4. 248 parse: the other
  14 are research props named without a diameter × pitch (`cfnq_45p1`, `nr640_5_15deg`, …).
- **Filter:** pitch over diameter 0.3–0.6, the multirotor range, and no `spec2`/`spec3`
  repeats of a prop already in. That leaves 94 props.
- **Per prop:** `k` is the mean of `CP / (2π · CT)` over the upper half of its tested speeds,
  the ones nearer hover, where the low-Reynolds error is smaller.

| Statistic | `k` |
|---|---|
| Median | 0.0618 |
| Range | 0.0430 (`ancf_16x6`) to 0.0910 (`da4002_5x2.65`) |
| 10th percentile | 0.0495 |
| 90th percentile | 0.0720 |
| 95th percentile | 0.0773 |
| Slope against pitch over diameter | +0.022 per unit |

**So:** a prop's diameter alone gives its yaw torque, within the spread; pitch barely moves it.
`lapwing::tuning::initial` takes the 95th percentile, 0.0773, which reads most props' drag high
(a low yaw rate P), and designs heading P on the least, 0.0430. Against a real prop the estimate
reads 0.85× (the most drag) to 1.80× (the least)
([copter initial gains](../tuning/copter-initial-gains.md#yaw-torque-from-prop-size)). The sim copters' yaw torque per thrust is about
twice the median (0.126 per meter of diameter; the [sim README](../../crates/lapwing-sim/README.md)'s **Limits**).

<details><summary>The fit (<code>python3 -I fit_k.py &lt;directory of the 262 files&gt;</code>)</summary>

```python
import sys, os, re, math, statistics
d = sys.argv[1]
rows = []
for f in sorted(os.listdir(d)):
    if 'static' not in f: continue
    txt = open(os.path.join(d, f)).read()
    if 'CT' not in txt: continue
    m = re.match(r'([a-z0-9]+)_([\d.]+)x([\d.]+)_', f)
    if not m: print('skip', f); continue
    dia, pitch = float(m.group(2)), m.group(3)
    pitch = float(pitch) if '.' in pitch or len(pitch) < 3 or float(pitch) < dia else float(pitch)/10
    if pitch > dia * 1.5: pitch /= 10  # 13x65 -> 6.5
    data = []
    for line in txt.splitlines()[1:]:
        p = line.split()
        if len(p) >= 3:
            rpm, ct, cp = map(float, p[:3])
            if ct > 0: data.append((rpm, ct, cp))
    if not data: continue
    # upper half of the RPM range: closer to hover RPM, less low-Reynolds error
    data.sort()
    top = data[len(data)//2:]
    k = statistics.mean(cp / (2 * math.pi * ct) for _, ct, cp in top)
    rows.append((f, dia, pitch, pitch / dia, k))
sel = [r for r in rows if 0.3 <= r[3] <= 0.6 and 'spec' not in r[0]]
for r in rows: print(f"{r[0]:45s} D={r[1]:5.1f} P/D={r[3]:.2f} k={r[4]:.4f} {'*' if r in sel else ''}")
ks = sorted(r[4] for r in sel)
n = len(ks)
def q(p):
    i = p * (n - 1); lo = int(i); return ks[lo] + (ks[min(lo+1, n-1)] - ks[lo]) * (i - lo)
print(f"all={len(rows)} selected={n} median={statistics.median(ks):.4f} min={ks[0]:.4f} max={ks[-1]:.4f} p10={q(0.1):.4f} p90={q(0.9):.4f} above_p90={sum(k > q(0.9) for k in ks)}")
xs = [r[3] for r in sel]; ys = [r[4] for r in sel]
mx, my = statistics.mean(xs), statistics.mean(ys)
slope = sum((x-mx)*(y-my) for x,y in zip(xs,ys)) / sum((x-mx)**2 for x in xs)
print(f"slope per P/D={slope:.4f}")
```
</details>

<details><summary>The 94 props, by k</summary>

| # | File | P/D | k |
|---|---|---|---|
| 1 | `ancf_16x6_0991od` | 0.38 | 0.0430 |
| 2 | `ancf_15x6_0967od` | 0.40 | 0.0444 |
| 3 | `apce_18x8_2184od` | 0.44 | 0.0459 |
| 4 | `ancf_14x6_0932od` | 0.43 | 0.0464 |
| 5 | `ancf_13x5_0603od` | 0.38 | 0.0469 |
| 6 | `ancf_10x4_0273od` | 0.40 | 0.0472 |
| 7 | `apce_16x8_2150od` | 0.50 | 0.0477 |
| 8 | `ancf_11x4_0823od` | 0.36 | 0.0489 |
| 9 | `apce_14x7_1006od` | 0.50 | 0.0492 |
| 10 | `apce_20x10_2210od` | 0.50 | 0.0494 |
| 11 | `ancf_12x5_0789od` | 0.42 | 0.0499 |
| 12 | `apce_13x65_0537od` | 0.50 | 0.0504 |
| 13 | `apce_12x6_0629od` | 0.50 | 0.0506 |
| 14 | `apce_18x10_2185od` | 0.56 | 0.0513 |
| 15 | `ancf_12x6_0721od` | 0.50 | 0.0520 |
| 16 | `ancf_15x8_0975od` | 0.53 | 0.0520 |
| 17 | `ancf_13x65_0570od` | 0.50 | 0.0522 |
| 18 | `ancf_16x8_0997od` | 0.50 | 0.0524 |
| 19 | `ancf_10x5_0755od` | 0.50 | 0.0540 |
| 20 | `ancf_12x65_0806od` | 0.54 | 0.0540 |
| 21 | `vp_140x45_0590rd` | 0.32 | 0.0546 |
| 22 | `magf_11x4_3021tg` | 0.36 | 0.0549 |
| 23 | `ma_11x4_rd0593` | 0.36 | 0.0551 |
| 24 | `grcp_11x4_rd0550` | 0.36 | 0.0563 |
| 25 | `ancf_10x6_0729od` | 0.60 | 0.0566 |
| 26 | `ancf_11x6_0874od` | 0.55 | 0.0570 |
| 27 | `apcsf_11x3.8_kt0542` | 0.35 | 0.0570 |
| 28 | `apce_11x5.5_kt0467` | 0.50 | 0.0572 |
| 29 | `magf_11x5_3027tg` | 0.45 | 0.0572 |
| 30 | `ancf_14x8_0942od` | 0.57 | 0.0582 |
| 31 | `apcsp_10x3_2643rd` | 0.30 | 0.0586 |
| 32 | `grcp_11x6_rd0556` | 0.55 | 0.0587 |
| 33 | `ancf_9x4_0889od` | 0.44 | 0.0588 |
| 34 | `gwsdd_9x5_0797rd` | 0.56 | 0.0592 |
| 35 | `magf_9x4_2586rd` | 0.44 | 0.0599 |
| 36 | `ancf_9x5_0882od` | 0.56 | 0.0600 |
| 37 | `gwsdd_10x6_jb0712` | 0.60 | 0.0602 |
| 38 | `apcsp_11x4_kt0503` | 0.36 | 0.0604 |
| 39 | `ancf_125x75_0914od` | 0.60 | 0.0606 |
| 40 | `apce_10x5_pg0819` | 0.50 | 0.0608 |
| 41 | `gwsdd_9x5_jb1002` | 0.56 | 0.0608 |
| 42 | `ma_11x6_kt0689` | 0.55 | 0.0611 |
| 43 | `apcsp_10x4_2644rd` | 0.40 | 0.0612 |
| 44 | `apcsp_11x5_rd0496` | 0.45 | 0.0613 |
| 45 | `apcsf_11x4.7_pg0526` | 0.43 | 0.0615 |
| 46 | `rusp_11x4_2952os` | 0.36 | 0.0615 |
| 47 | `ma_9x4_rd0894` | 0.44 | 0.0617 |
| 48 | `apce_9x4.5_rd0995` | 0.50 | 0.0620 |
| 49 | `apcsf_9x3.8_2553rd` | 0.42 | 0.0620 |
| 50 | `grsn_11x6_rd0665` | 0.55 | 0.0620 |
| 51 | `kavfk_9x4_2591rd` | 0.44 | 0.0622 |
| 52 | `grcp_9x4_rd0923` | 0.44 | 0.0625 |
| 53 | `da4002_9x2.85_1115ga` | 0.32 | 0.0628 |
| 54 | `grcsp_9x5_kt0958` | 0.56 | 0.0629 |
| 55 | `gwssf_11x4.7_jb0563` | 0.43 | 0.0632 |
| 56 | `magf_8x4_2891rd` | 0.50 | 0.0635 |
| 57 | `gwssf_8x4.3_2869rd` | 0.54 | 0.0637 |
| 58 | `da4052_5x1.58_1160rd` | 0.32 | 0.0641 |
| 59 | `grcp_10x6_rd0851` | 0.60 | 0.0643 |
| 60 | `apcsp_10x5_2651rd` | 0.50 | 0.0645 |
| 61 | `apcff_9x4_1016rd` | 0.44 | 0.0646 |
| 62 | `apcsf_10x4.7_kt0835` | 0.47 | 0.0646 |
| 63 | `magf_9x5_2587rd` | 0.56 | 0.0646 |
| 64 | `apcsf_9x4.7_kt1032` | 0.52 | 0.0647 |
| 65 | `apc29ff_9x4_2534rd` | 0.44 | 0.0650 |
| 66 | `grsn_9x4_2575rd` | 0.44 | 0.0655 |
| 67 | `grsn_10x6_rd0779` | 0.60 | 0.0657 |
| 68 | `gwsdd_5x3_0323rd` | 0.60 | 0.0659 |
| 69 | `gwssf_9x4.7_kt0965` | 0.52 | 0.0660 |
| 70 | `da4052_9x4.76_1060rd` | 0.53 | 0.0662 |
| 71 | `apce_8x4_2791rd` | 0.50 | 0.0663 |
| 72 | `kavfk_11x6_2972rd` | 0.55 | 0.0663 |
| 73 | `gwssf_10x4.7_jb0875` | 0.47 | 0.0667 |
| 74 | `apcsf_8x3.8_2777rd` | 0.47 | 0.0677 |
| 75 | `grsn_9x5_rd0929` | 0.56 | 0.0677 |
| 76 | `ef_130x70_0350rd` | 0.54 | 0.0683 |
| 77 | `apcsp_11x6_rd0488` | 0.55 | 0.0685 |
| 78 | `da4052_9x2.85_1055rd` | 0.32 | 0.0686 |
| 79 | `gwsdd_2.5x0.8_0500rd` | 0.32 | 0.0690 |
| 80 | `apc29ff_9x5_kt1025` | 0.56 | 0.0697 |
| 81 | `da4052_5x2.65_1142ga` | 0.53 | 0.0699 |
| 82 | `apcsp_8x4_2681rd` | 0.50 | 0.0702 |
| 83 | `gwsdd_2.5x1_0456rd` | 0.40 | 0.0710 |
| 84 | `apcsp_10x6_pg0802` | 0.60 | 0.0720 |
| 85 | `da4002_5x1.58_1137ga` | 0.32 | 0.0720 |
| 86 | `grcsp_10x6_jb0867` | 0.60 | 0.0722 |
| 87 | `da4002_9x4.76_1120ga` | 0.53 | 0.0725 |
| 88 | `magf_7x4_2911cm` | 0.57 | 0.0745 |
| 89 | `mas_10x5_kt0745` | 0.50 | 0.0766 |
| 90 | `kyosho_10x6_jb0762` | 0.60 | 0.0785 |
| 91 | `apcsp_4.2x2_0597rd` | 0.48 | 0.0786 |
| 92 | `mas_9x5_pg0900` | 0.56 | 0.0805 |
| 93 | `pl_57x20_0531rd` | 0.35 | 0.0870 |
| 94 | `da4002_5x2.65_1126rd` | 0.53 | 0.0910 |

</details>
