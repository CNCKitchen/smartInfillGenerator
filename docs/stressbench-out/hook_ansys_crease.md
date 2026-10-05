
#### Crease diagnostic (max per region, % vs Ansys; crease = vertices at z = 2 / 7)

edge-proj = the crease reading with BOTH faces' tractions removed: at a convex edge between two free faces the stress is uniaxial along the edge, so von Mises = |t·σ·t| with t the edge direction (the wall's plan-view tangent).

| field | reader | peak % @ (s, z) | crease % | crease edge-proj % | face interior % | chamfers % |
|---|---|---|---|---|---|---|
| global h=0.5 | painted | -4.4 @ (11.4, 2.0) | -4.4 | NaN | -5.2 | -16.9 |
| global h=0.5 | shellS | -1.8 @ (11.6, 2.8) | -3.4 | NaN | -1.8 | -11.4 |
| global h=0.5 | A1u default | -0.3 @ (11.4, 2.0) | -0.3 | +2.1 | -0.8 | -11.3 |
| global h=0.5 | A1u cone 20 deg | -0.3 @ (11.4, 2.0) | -0.3 | +2.1 | -0.8 | -11.3 |
| global h=0.5 | A1u cone 40 deg | -0.1 @ (11.4, 2.0) | -0.1 | +1.0 | -0.8 | -11.2 |
| global h=0.5 | A1u fixed r 4.5 (no adapt) | -0.9 @ (11.4, 2.0) | -0.9 | +1.5 | -1.6 | -11.2 |
| global h=0.5 | A1u no traction (beta 0) | -0.3 @ (11.4, 2.0) | -0.3 | +1.7 | -1.3 | -12.0 |
| box h=0.5 (box h=0.125) | painted | +0.2 @ (11.4, 2.0) | +0.2 | NaN | +0.2 | -13.1 |
| box h=0.5 (box h=0.125) | shellS | -1.5 @ (12.1, 3.2) | -1.7 | NaN | -1.5 | -11.0 |
| box h=0.5 (box h=0.125) | A1u default | +5.2 @ (11.4, 2.0) | +5.2 | +7.2 | +0.5 | -10.4 |
| box h=0.5 (box h=0.125) | A1u cone 20 deg | +5.2 @ (11.4, 2.0) | +5.2 | +7.2 | +0.5 | -10.4 |
| box h=0.5 (box h=0.125) | A1u cone 40 deg | +5.1 @ (11.4, 2.0) | +5.1 | +6.0 | +0.5 | -10.4 |
| box h=0.5 (box h=0.125) | A1u fixed r 4.5 (no adapt) | +3.6 @ (11.4, 2.0) | +3.6 | +5.6 | +3.1 | -10.2 |
| box h=0.5 (box h=0.125) | A1u no traction (beta 0) | +7.0 @ (11.4, 2.0) | +7.0 | +9.4 | +1.5 | -10.5 |
| global h=0.35 | painted | +4.0 @ (10.7, 6.2) | +2.5 | NaN | +4.0 | -12.7 |
| global h=0.35 | shellS | +5.4 @ (10.7, 5.3) | -1.3 | NaN | +5.4 | -10.1 |
| global h=0.35 | A1u default | +6.0 @ (10.7, 6.2) | +3.0 | +5.4 | +6.0 | -10.1 |
| global h=0.35 | A1u cone 20 deg | +6.0 @ (10.7, 6.2) | +3.0 | +5.4 | +6.0 | -10.1 |
| global h=0.35 | A1u cone 40 deg | +6.0 @ (10.7, 6.2) | +2.9 | +4.0 | +6.0 | -10.1 |
| global h=0.35 | A1u fixed r 4.5 (no adapt) | +4.2 @ (10.7, 6.2) | +1.6 | +4.2 | +4.2 | -10.3 |
| global h=0.35 | A1u no traction (beta 0) | +8.6 @ (10.7, 6.2) | +4.1 | +6.0 | +8.6 | -10.4 |
| box h=0.35 (box h=0.0875) | painted | +5.7 @ (10.7, 6.2) | +2.2 | NaN | +5.7 | -13.5 |
| box h=0.35 (box h=0.0875) | shellS | -1.1 @ (11.1, 5.8) | -1.4 | NaN | -1.1 | -11.3 |
| box h=0.35 (box h=0.0875) | A1u default | +6.1 @ (11.4, 7.0) | +6.1 | +8.1 | +3.8 | -9.9 |
| box h=0.35 (box h=0.0875) | A1u cone 20 deg | +6.1 @ (11.4, 7.0) | +6.1 | +8.1 | +3.8 | -9.9 |
| box h=0.35 (box h=0.0875) | A1u cone 40 deg | +5.2 @ (11.4, 7.0) | +5.2 | +6.1 | +3.8 | -9.9 |
| box h=0.35 (box h=0.0875) | A1u fixed r 4.5 (no adapt) | +6.3 @ (10.7, 6.2) | +5.3 | +7.3 | +6.3 | -9.3 |
| box h=0.35 (box h=0.0875) | A1u no traction (beta 0) | +9.6 @ (12.3, 7.0) | +9.6 | +11.9 | +5.6 | -9.8 |
| global h=0.25 | painted | -4.0 @ (11.4, 2.0) | -4.0 | NaN | -4.3 | -12.1 |
| global h=0.25 | shellS | -2.4 @ (12.6, 2.8) | -2.9 | NaN | -2.4 | -11.8 |
| global h=0.25 | A1u default | +0.2 @ (11.4, 2.0) | +0.2 | +2.0 | -1.9 | -10.7 |
| global h=0.25 | A1u cone 20 deg | +0.2 @ (11.4, 2.0) | +0.2 | +2.0 | -1.9 | -10.7 |
| global h=0.25 | A1u cone 40 deg | +0.3 @ (11.4, 2.0) | +0.3 | +1.1 | -1.9 | -10.7 |
| global h=0.25 | A1u fixed r 4.5 (no adapt) | -0.5 @ (11.4, 2.0) | -0.5 | +1.2 | -1.0 | -10.8 |
| global h=0.25 | A1u no traction (beta 0) | +0.1 @ (12.3, 2.0) | +0.1 | +1.8 | -2.1 | -10.9 |
| box h=0.25 (box h=0.0625) | painted | +1.5 @ (10.5, 2.0) | +1.5 | NaN | -0.5 | -11.6 |
| box h=0.25 (box h=0.0625) | shellS | -1.6 @ (11.6, 2.8) | -1.8 | NaN | -1.6 | -11.7 |
| box h=0.25 (box h=0.0625) | A1u default | +4.6 @ (12.3, 2.0) | +4.6 | +6.6 | +1.7 | -10.5 |
| box h=0.25 (box h=0.0625) | A1u cone 20 deg | +4.6 @ (12.3, 2.0) | +4.6 | +6.6 | +1.7 | -10.5 |
| box h=0.25 (box h=0.0625) | A1u cone 40 deg | +4.2 @ (12.3, 2.0) | +4.2 | +4.7 | +1.7 | -10.5 |
| box h=0.25 (box h=0.0625) | A1u fixed r 4.5 (no adapt) | +3.4 @ (11.6, 2.8) | +2.8 | +3.9 | +3.4 | -10.5 |
| box h=0.25 (box h=0.0625) | A1u no traction (beta 0) | +6.4 @ (12.3, 2.0) | +6.4 | +7.0 | +2.8 | -10.4 |
