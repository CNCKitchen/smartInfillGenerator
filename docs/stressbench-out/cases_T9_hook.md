
### T9 two-material FDM plate (60×30 quarter, a = 3, t = 4, wall/skin w = 0.8 at E, infill 0.3 E; nu = 0.35)

Conforming body-fitted HEX27 reference (wall ring and skin layer meshed exactly):

| level | elems | iters | σθθ peak on bore (wall) | σθθ at the wall/infill interface r = a + w |
|---|---|---|---|---|
| 0 | 320 | 180 | 4.50062 | 1.95870 |
| 1 | 2560 | 279 | 4.47058 | 1.97530 |
| 2 | 20480 | 413 | 4.45952 | 1.98078 |

reference peak: p=1.44 f_ext=4.4531 GCI=0.181% asym=0.998

| h (wall cells) | method | max | err % | p99.9 % |
|---|---|---|---|---|
| 0.4 (2) | cells | 3.8262 | -14.08 | -14.08 |
| 0.4 (2) | cellsF3 | 3.9925 | -10.34 | -10.34 |
| 0.4 (2) | nearest | 3.8262 | -14.08 | -14.08 |
| 0.4 (2) | painted | 3.6271 | -18.55 | -18.64 |
| 0.4 (2) | mapT | 3.6164 | -18.79 | -18.83 |
| 0.4 (2) | mapF3 | 4.1296 | -7.26 | -8.24 |
| 0.4 (2) | shell | 4.5800 | +2.85 | +2.35 |
| 0.4 (2) | shellS | 4.4778 | +0.56 | +0.11 |
| 0.2 (4) | cells | 4.1856 | -6.01 | -6.01 |
| 0.2 (4) | cellsF3 | 4.0280 | -9.55 | -9.55 |
| 0.2 (4) | nearest | 4.1856 | -6.01 | -6.01 |
| 0.2 (4) | painted | 4.0506 | -9.04 | -9.18 |
| 0.2 (4) | mapT | 4.0463 | -9.13 | -9.27 |
| 0.2 (4) | mapF3 | 4.0804 | -8.37 | -8.51 |
| 0.2 (4) | shell | 4.6929 | +5.39 | +4.83 |
| 0.2 (4) | shellS | 4.6041 | +3.39 | +3.34 |
| 0.1 (8) | cells | 4.6136 | +3.60 | +3.60 |
| 0.1 (8) | cellsF3 | 4.4725 | +0.44 | +0.44 |
| 0.1 (8) | nearest | 4.6136 | +3.60 | +3.60 |
| 0.1 (8) | painted | 4.4312 | -0.49 | -0.55 |
| 0.1 (8) | mapT | 4.4272 | -0.58 | -0.64 |
| 0.1 (8) | mapF3 | 4.4702 | +0.38 | +0.25 |
| 0.1 (8) | shell | 5.0033 | +12.36 | +12.16 |
| 0.1 (8) | shellS | 4.9339 | +10.80 | +10.77 |

### CNCKTestHook (sample model; canned loads; nu = 0.35) — self-consistency, mottling, band calibration

| mode | h | hot-spot face | painted peak | shellS peak | cells peak | mottling RMS % (1.5 mm) | band | quality | recovered peak | raw bound |
|---|---|---|---|---|---|---|---|---|---|---|
| solid | 0.6 | 37 | 27.83 | 31.38 | 28.18 | 4.8 | 0.044 | resolved | 27.49 | 28.70 |
| solid | 0.3 | 37 | 28.69 | 30.12 | 31.09 | 3.3 | 0.096 | marginal | 28.37 | 31.09 |
| solid | 0.15 | 37 | 30.98 | 30.22 | 34.15 | 4.2 | 0.163 | marginal | 29.37 | 34.15 |
| as printed | 0.6 | 87 | 47.75 | 57.73 | 52.80 | 4.4 | 0.000 | resolved | 68.23 | 68.23 |
| as printed | 0.3 | 87 | 58.61 | 58.41 | 64.68 | 5.5 | 0.000 | resolved | 94.75 | 94.75 |
| as printed | 0.15 | 87 | 59.80 | 57.43 | 65.08 | 5.5 | 0.000 | resolved | 112.17 | 112.17 |
