
### T8r0.5 (nu = 0.3)

**tension** reference S1 = 34.275 MPa (axisymmetric Q9, GCI 0.0123 %)

| T8r0.5 tension h=0.8 (0.6 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 80 | 14.966 | -56.33 | -56.33 | -56.33 | 0.76 | 51.10 |
| cellsF3 | 80 | 9.109 | -73.42 | -73.42 | -73.42 | 0.02 | 67.12 |
| nearest | 9435 | 14.966 | -56.33 | -56.33 | -56.33 | 0.60 | 43.70 |
| painted | 9435 | 15.877 | -53.68 | -54.55 | -56.99 | 0.22 | 39.37 |
| mapT | 9435 | 15.232 | -55.56 | -56.40 | -59.07 | 0.22 | 40.96 |
| mapF3 | 9435 | 10.071 | -70.62 | -71.13 | -71.83 | 0.22 | 50.35 |
| shell | 3145 | 16.366 | -52.25 | -53.10 | -54.88 | 0.16 | 43.94 |
| shellS | 9435 | 15.652 | -54.33 | -55.30 | -56.64 | 0.22 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 14.5 % / MAX 23.6 %; mapF3 RMS 12.4 % / MAX 19.8 %; shell 0 by construction

solve: 36864 cells (12667 solid), 55 MGCG iters, 0.55 s solve, 0.06 s voxelize, converged=true

![T8r0.5 tension h=0.8](stressbench-img/T8r0.5_tension_h0.8.png)

| T8r0.5 tension h=0.4 (1.2 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 283 | 28.559 | -16.68 | -16.68 | -17.69 | 0.60 | 29.19 |
| cellsF3 | 283 | 15.408 | -55.05 | -55.05 | -55.06 | 0.68 | 58.18 |
| nearest | 9435 | 28.559 | -16.68 | -16.68 | -16.71 | 1.20 | 22.56 |
| painted | 9435 | 21.675 | -36.76 | -36.79 | -37.54 | 0.11 | 25.26 |
| mapT | 9435 | 21.048 | -38.59 | -38.62 | -39.05 | 0.11 | 26.64 |
| mapF3 | 9435 | 13.488 | -60.65 | -60.68 | -61.64 | 0.43 | 45.80 |
| shell | 3145 | 26.396 | -22.99 | -23.07 | -24.68 | 0.44 | 28.58 |
| shellS | 9435 | 22.828 | -33.40 | -33.44 | -36.01 | 0.22 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 18.0 % / MAX 31.0 %; mapF3 RMS 12.9 % / MAX 20.7 %; shell 0 by construction

solve: 294912 cells (95976 solid), 80 MGCG iters, 2.47 s solve, 0.27 s voxelize, converged=true

![T8r0.5 tension h=0.4](stressbench-img/T8r0.5_tension_h0.4.png)

| T8r0.5 tension h=0.2 (2.5 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 868 | 36.670 | +6.99 | +6.99 | +3.88 | 0.28 | 16.02 |
| cellsF3 | 868 | 19.399 | -43.40 | -43.40 | -43.63 | 0.87 | 38.05 |
| nearest | 9435 | 36.670 | +6.99 | +6.99 | +4.15 | 0.44 | 18.83 |
| painted | 9435 | 26.899 | -21.52 | -21.57 | -22.12 | 0.21 | 14.42 |
| mapT | 9435 | 26.210 | -23.53 | -23.58 | -24.25 | 0.21 | 15.50 |
| mapF3 | 9435 | 18.396 | -46.33 | -46.38 | -46.84 | 0.87 | 34.46 |
| shell | 3145 | 30.547 | -10.88 | -11.08 | -12.75 | 0.00 | 16.96 |
| shellS | 9435 | 26.776 | -21.88 | -21.90 | -23.25 | 0.21 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 14.9 % / MAX 26.4 %; mapF3 RMS 13.8 % / MAX 21.6 %; shell 0 by construction

solve: 1638400 cells (751605 solid), 111 MGCG iters, 16.30 s solve, 2.04 s voxelize, converged=true

![T8r0.5 tension h=0.2](stressbench-img/T8r0.5_tension_h0.2.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -56.3 / -16.7 / +7.0 | 0.74 | +42.01 | 40.92 |
| cellsF3 | -73.4 / -55.0 / -43.4 | 0.66 | -23.28 | 44.45 |
| nearest | -56.3 / -16.7 / +7.0 | 0.74 | +42.01 | 40.92 |
| painted | -53.7 / -36.8 / -21.5 | 0.15 | +117.43 | 221.32 |
| mapT | -55.6 / -38.6 / -23.5 | 0.17 | +95.36 | 194.35 |
| mapF3 | -70.6 / -60.6 / -46.3 | -0.52 | NaN | 80.05 |
| shell | -52.3 / -23.0 / -10.9 | 1.27 | -2.32 | 12.00 |
| shellS | -54.3 / -33.4 / -21.9 | 0.86 | -7.79 | 22.54 |

**bending** reference S1 = 231.411 MPa (axisymmetric Q9, GCI 0.0007 %)

| T8r0.5 bending h=0.8 (0.6 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 80 | 86.327 | -62.70 | -62.70 | -62.70 | 0.91 | 63.72 |
| cellsF3 | 80 | 45.898 | -80.17 | -80.17 | -80.17 | 0.14 | 79.46 |
| nearest | 9435 | 86.327 | -62.70 | -62.70 | -62.70 | 0.68 | 43.40 |
| painted | 9435 | 89.759 | -61.21 | -61.26 | -63.31 | 1.52 | 43.46 |
| mapT | 9435 | 83.717 | -63.82 | -64.12 | -66.20 | 1.68 | 46.14 |
| mapF3 | 9435 | 48.039 | -79.24 | -79.48 | -80.35 | 3.06 | 57.66 |
| shell | 3145 | 97.269 | -57.97 | -58.59 | -61.31 | 2.34 | 49.61 |
| shellS | 9435 | 96.616 | -58.25 | -59.10 | -62.49 | 0.42 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.6 % / MAX 21.4 %; mapF3 RMS 7.4 % / MAX 15.1 %; shell 0 by construction

solve: 36864 cells (12667 solid), 55 MGCG iters, 0.46 s solve, 0.06 s voxelize, converged=true

![T8r0.5 bending h=0.8](stressbench-img/T8r0.5_bending_h0.8.png)

| T8r0.5 bending h=0.4 (1.2 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 283 | 188.580 | -18.51 | -18.51 | -23.40 | 2.80 | 34.06 |
| cellsF3 | 283 | 96.835 | -58.15 | -58.15 | -58.79 | 3.50 | 54.06 |
| nearest | 9435 | 188.580 | -18.51 | -18.51 | -23.40 | 2.40 | 26.79 |
| painted | 9435 | 141.616 | -38.80 | -39.08 | -40.97 | 2.40 | 29.84 |
| mapT | 9435 | 138.696 | -40.07 | -40.44 | -42.10 | 2.40 | 30.29 |
| mapF3 | 9435 | 79.597 | -65.60 | -65.77 | -67.03 | 4.82 | 48.52 |
| shell | 3145 | 168.749 | -27.08 | -27.79 | -31.34 | 2.62 | 32.23 |
| shellS | 9435 | 138.476 | -40.16 | -40.36 | -41.69 | 1.92 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 12.6 % / MAX 29.6 %; mapF3 RMS 8.8 % / MAX 18.8 %; shell 0 by construction

solve: 294912 cells (95976 solid), 76 MGCG iters, 1.97 s solve, 0.27 s voxelize, converged=true

![T8r0.5 bending h=0.4](stressbench-img/T8r0.5_bending_h0.4.png)

| T8r0.5 bending h=0.2 (2.5 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 868 | 231.753 | +0.15 | +0.15 | -13.73 | 4.97 | 15.55 |
| cellsF3 | 868 | 127.013 | -45.11 | -45.11 | -50.25 | 5.18 | 34.95 |
| nearest | 9435 | 231.753 | +0.15 | +0.15 | -7.66 | 4.79 | 18.28 |
| painted | 9435 | 177.886 | -23.13 | -23.94 | -29.16 | 4.17 | 20.61 |
| mapT | 9435 | 172.527 | -25.45 | -25.82 | -30.67 | 4.17 | 21.34 |
| mapF3 | 9435 | 113.007 | -51.17 | -51.64 | -53.23 | 4.47 | 37.22 |
| shell | 3145 | 196.479 | -15.10 | -15.89 | -20.33 | 5.16 | 21.29 |
| shellS | 9435 | 176.431 | -23.76 | -24.84 | -27.35 | 5.36 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 10.4 % / MAX 24.6 %; mapF3 RMS 9.6 % / MAX 20.9 %; shell 0 by construction

solve: 1638400 cells (751605 solid), 107 MGCG iters, 11.66 s solve, 1.25 s voxelize, converged=true

![T8r0.5 bending h=0.2](stressbench-img/T8r0.5_bending_h0.2.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -62.7 / -18.5 / +0.1 | 1.24 | +13.78 | 17.02 |
| cellsF3 | -80.2 / -58.2 / -45.1 | 0.76 | -26.16 | 43.18 |
| nearest | -62.7 / -18.5 / +0.1 | 1.24 | +13.78 | 17.02 |
| painted | -61.2 / -38.8 / -23.1 | 0.52 | +13.34 | 59.31 |
| mapT | -63.8 / -40.1 / -25.4 | 0.70 | -2.06 | 39.21 |
| mapF3 | -79.2 / -65.6 / -51.2 | -0.08 | NaN | 88.69 |
| shell | -58.0 / -27.1 / -15.1 | 1.37 | -7.50 | 11.18 |
| shellS | -58.2 / -40.2 / -23.8 | 0.14 | +135.62 | 261.31 |

### T8r1 (nu = 0.3)

**tension** reference S1 = 26.919 MPa (axisymmetric Q9, GCI 0.0364 %)

| T8r1 tension h=0.8 (1.2 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 141 | 25.810 | -4.12 | -4.12 | -4.59 | 0.36 | 20.46 |
| cellsF3 | 141 | 12.537 | -53.43 | -53.43 | -53.56 | 0.36 | 36.14 |
| nearest | 8979 | 25.810 | -4.12 | -4.12 | -4.59 | 0.13 | 33.24 |
| painted | 8979 | 17.180 | -36.18 | -37.02 | -39.40 | 0.36 | 26.51 |
| mapT | 8979 | 16.766 | -37.72 | -38.71 | -41.16 | 0.36 | 27.74 |
| mapF3 | 8979 | 11.496 | -57.30 | -57.69 | -58.62 | 0.36 | 40.13 |
| shell | 2993 | 18.937 | -29.65 | -30.01 | -33.42 | 0.28 | 28.61 |
| shellS | 8979 | 17.900 | -33.51 | -34.26 | -35.87 | 0.36 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 13.9 % / MAX 21.7 %; mapF3 RMS 13.4 % / MAX 20.1 %; shell 0 by construction

solve: 36864 cells (12667 solid), 55 MGCG iters, 0.50 s solve, 0.07 s voxelize, converged=true

![T8r1 tension h=0.8](stressbench-img/T8r1_tension_h0.8.png)

| T8r1 tension h=0.4 (2.5 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 451 | 26.476 | -1.65 | -1.65 | -6.92 | 0.47 | 16.40 |
| cellsF3 | 451 | 15.699 | -41.68 | -41.68 | -41.89 | 0.72 | 33.10 |
| nearest | 8979 | 26.476 | -1.65 | -1.65 | -2.70 | 0.76 | 15.71 |
| painted | 8979 | 21.261 | -21.02 | -21.85 | -22.44 | 0.22 | 16.37 |
| mapT | 8979 | 20.744 | -22.94 | -23.17 | -24.11 | 0.22 | 17.46 |
| mapF3 | 8979 | 15.014 | -44.23 | -44.27 | -45.07 | 0.72 | 33.02 |
| shell | 2993 | 23.883 | -11.28 | -11.42 | -15.32 | 0.43 | 17.00 |
| shellS | 8979 | 21.890 | -18.68 | -20.33 | -21.87 | 0.27 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 13.5 % / MAX 25.6 %; mapF3 RMS 13.8 % / MAX 21.6 %; shell 0 by construction

solve: 294912 cells (96076 solid), 80 MGCG iters, 2.31 s solve, 0.29 s voxelize, converged=true

![T8r1 tension h=0.4](stressbench-img/T8r1_tension_h0.4.png)

| T8r1 tension h=0.2 (5.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 1725 | 26.892 | -0.10 | -0.14 | -3.55 | 0.18 | 9.55 |
| cellsF3 | 1725 | 19.383 | -27.99 | -28.05 | -28.67 | 0.91 | 21.47 |
| nearest | 8979 | 26.892 | -0.10 | -0.10 | -3.21 | 0.53 | 9.83 |
| painted | 8979 | 23.258 | -13.60 | -13.64 | -14.65 | 0.53 | 8.44 |
| mapT | 8979 | 22.854 | -15.10 | -15.14 | -15.95 | 0.53 | 9.29 |
| mapF3 | 8979 | 18.708 | -30.50 | -30.52 | -30.90 | 0.45 | 22.13 |
| shell | 2993 | 26.472 | -1.66 | -2.37 | -5.20 | 0.20 | 7.15 |
| shellS | 8979 | 24.624 | -8.52 | -9.21 | -10.10 | 0.53 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.3 % / MAX 19.6 %; mapF3 RMS 12.4 % / MAX 20.5 %; shell 0 by construction

solve: 1638400 cells (752308 solid), 106 MGCG iters, 13.96 s solve, 1.27 s voxelize, converged=true

![T8r1 tension h=0.2](stressbench-img/T8r1_tension_h0.2.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -4.1 / -1.6 / -0.1 | 0.68 | +2.46 | 3.20 |
| cellsF3 | -53.4 / -41.7 / -28.0 | -0.22 | NaN | 57.02 |
| nearest | -4.1 / -1.6 / -0.1 | 0.68 | +2.46 | 3.20 |
| painted | -36.2 / -21.0 / -13.6 | 1.03 | -6.49 | 10.29 |
| mapT | -37.7 / -22.9 / -15.1 | 0.92 | -6.25 | 13.03 |
| mapF3 | -57.3 / -44.2 / -30.5 | -0.07 | NaN | 59.24 |
| shell | -29.7 / -11.3 / -1.7 | 0.93 | +8.90 | 13.43 |
| shellS | -33.5 / -18.7 / -8.5 | 0.55 | +13.60 | 30.23 |

**bending** reference S1 = 183.370 MPa (axisymmetric Q9, GCI 0.0083 %)

| T8r1 bending h=0.8 (1.2 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 141 | 150.030 | -18.18 | -18.18 | -21.71 | 2.16 | 28.06 |
| cellsF3 | 141 | 67.664 | -63.10 | -63.10 | -65.40 | 3.27 | 46.63 |
| nearest | 8979 | 150.030 | -18.18 | -18.18 | -21.71 | 1.72 | 30.25 |
| painted | 8979 | 101.654 | -44.56 | -44.85 | -47.95 | 1.65 | 31.40 |
| mapT | 8979 | 97.758 | -46.69 | -47.05 | -50.59 | 1.65 | 33.77 |
| mapF3 | 8979 | 57.789 | -68.49 | -69.03 | -71.36 | 3.12 | 47.89 |
| shell | 2993 | 118.837 | -35.19 | -35.42 | -40.72 | 0.27 | 32.78 |
| shellS | 8979 | 113.673 | -38.01 | -39.17 | -41.18 | 0.35 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.2 % / MAX 19.1 %; mapF3 RMS 8.2 % / MAX 15.9 %; shell 0 by construction

solve: 36864 cells (12667 solid), 55 MGCG iters, 1.13 s solve, 0.14 s voxelize, converged=true

![T8r1 bending h=0.8](stressbench-img/T8r1_bending_h0.8.png)

| T8r1 bending h=0.4 (2.5 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 451 | 167.857 | -8.46 | -8.46 | -17.11 | 2.31 | 12.73 |
| cellsF3 | 451 | 100.323 | -45.29 | -45.29 | -50.78 | 4.00 | 29.45 |
| nearest | 8979 | 167.857 | -8.46 | -8.46 | -17.11 | 2.40 | 19.40 |
| painted | 8979 | 138.504 | -24.47 | -24.65 | -28.69 | 2.19 | 20.22 |
| mapT | 8979 | 136.528 | -25.54 | -25.85 | -30.16 | 2.19 | 20.90 |
| mapF3 | 8979 | 89.405 | -51.24 | -51.51 | -53.12 | 3.64 | 35.84 |
| shell | 2993 | 151.703 | -17.27 | -18.54 | -22.75 | 2.54 | 20.41 |
| shellS | 8979 | 139.406 | -23.98 | -25.17 | -28.91 | 3.03 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.3 % / MAX 20.7 %; mapF3 RMS 9.3 % / MAX 20.0 %; shell 0 by construction

solve: 294912 cells (96076 solid), 76 MGCG iters, 2.67 s solve, 0.36 s voxelize, converged=true

![T8r1 bending h=0.4](stressbench-img/T8r1_bending_h0.4.png)

| T8r1 bending h=0.2 (5.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 1725 | 174.035 | -5.09 | -5.36 | -15.16 | 4.96 | 14.04 |
| cellsF3 | 1725 | 127.300 | -30.58 | -30.72 | -36.64 | 5.42 | 26.35 |
| nearest | 8979 | 174.035 | -5.09 | -5.36 | -13.72 | 5.24 | 15.10 |
| painted | 8979 | 152.741 | -16.70 | -18.51 | -20.78 | 4.38 | 12.98 |
| mapT | 8979 | 149.621 | -18.40 | -19.43 | -22.31 | 4.38 | 13.81 |
| mapF3 | 8979 | 116.763 | -36.32 | -38.34 | -40.25 | 4.66 | 26.34 |
| shell | 2993 | 170.317 | -7.12 | -7.57 | -12.54 | 4.10 | 10.84 |
| shellS | 8979 | 160.777 | -12.32 | -12.48 | -15.63 | 4.41 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 6.5 % / MAX 18.3 %; mapF3 RMS 8.6 % / MAX 19.8 %; shell 0 by construction

solve: 1638400 cells (752308 solid), 107 MGCG iters, 13.57 s solve, 1.54 s voxelize, converged=true

![T8r1 bending h=0.2](stressbench-img/T8r1_bending_h0.2.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -18.2 / -8.5 / -5.1 | 1.53 | -3.30 | 2.35 |
| cellsF3 | -63.1 / -45.3 / -30.6 | 0.28 | +39.27 | 125.77 |
| nearest | -18.2 / -8.5 / -5.1 | 1.53 | -3.30 | 2.35 |
| painted | -44.6 / -24.5 / -16.7 | 1.37 | -11.82 | 7.34 |
| mapT | -46.7 / -25.5 / -18.4 | 1.57 | -14.76 | 5.58 |
| mapF3 | -68.5 / -51.2 / -36.3 | 0.21 | +59.56 | 188.23 |
| shell | -35.2 / -17.3 / -7.1 | 0.82 | +6.14 | 17.84 |
| shellS | -38.0 / -24.0 / -12.3 | 0.27 | +44.79 | 81.42 |

### T8r2 (nu = 0.3)

**tension** reference S1 = 21.688 MPa (axisymmetric Q9, GCI 0.0130 %)

| T8r2 tension h=0.8 (2.5 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 247 | 20.895 | -3.66 | -3.66 | -12.76 | 0.90 | 17.06 |
| cellsF3 | 247 | 12.913 | -40.46 | -40.46 | -40.69 | 0.36 | 30.20 |
| nearest | 9228 | 20.895 | -3.66 | -3.66 | -12.76 | 1.00 | 16.34 |
| painted | 9228 | 16.510 | -23.87 | -23.95 | -25.49 | 0.22 | 14.39 |
| mapT | 9228 | 16.179 | -25.40 | -25.62 | -26.52 | 0.22 | 16.57 |
| mapF3 | 9228 | 12.730 | -41.30 | -41.41 | -43.34 | 0.57 | 28.54 |
| shell | 3076 | 19.993 | -7.82 | -7.98 | -11.93 | 0.74 | 12.67 |
| shellS | 9228 | 18.024 | -16.90 | -17.30 | -18.83 | 0.61 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 10.6 % / MAX 20.1 %; mapF3 RMS 12.2 % / MAX 20.7 %; shell 0 by construction

solve: 36864 cells (12676 solid), 57 MGCG iters, 0.59 s solve, 0.06 s voxelize, converged=true

![T8r2 tension h=0.8](stressbench-img/T8r2_tension_h0.8.png)

| T8r2 tension h=0.4 (5.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 919 | 21.725 | +0.17 | +0.17 | -6.06 | 0.62 | 8.09 |
| cellsF3 | 919 | 15.835 | -26.99 | -26.99 | -27.32 | 0.63 | 19.02 |
| nearest | 9228 | 21.725 | +0.17 | +0.17 | -5.43 | 0.35 | 7.78 |
| painted | 9228 | 18.517 | -14.62 | -14.66 | -15.97 | 0.35 | 8.24 |
| mapT | 9228 | 18.210 | -16.04 | -16.07 | -17.00 | 0.35 | 9.14 |
| mapF3 | 9228 | 15.363 | -29.16 | -29.18 | -30.12 | 1.14 | 21.88 |
| shell | 3076 | 20.105 | -7.30 | -8.15 | -10.23 | 0.62 | 7.66 |
| shellS | 9228 | 19.243 | -11.27 | -11.41 | -13.47 | 0.35 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 7.9 % / MAX 19.3 %; mapF3 RMS 11.1 % / MAX 19.0 %; shell 0 by construction

solve: 294912 cells (96466 solid), 79 MGCG iters, 2.34 s solve, 0.27 s voxelize, converged=true

![T8r2 tension h=0.4](stressbench-img/T8r2_tension_h0.4.png)

| T8r2 tension h=0.2 (10.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 3393 | 23.807 | +9.77 | +6.50 | -3.23 | 1.42 | 7.97 |
| cellsF3 | 3393 | 18.689 | -13.83 | -13.96 | -15.15 | 0.29 | 14.81 |
| nearest | 9228 | 23.807 | +9.77 | +9.56 | +0.58 | 0.86 | 9.45 |
| painted | 9228 | 20.166 | -7.02 | -9.22 | -9.75 | 0.86 | 7.07 |
| mapT | 9228 | 19.783 | -8.78 | -9.86 | -10.69 | 0.86 | 7.47 |
| mapF3 | 9228 | 18.044 | -16.80 | -16.81 | -17.57 | 0.71 | 14.52 |
| shell | 3076 | 23.397 | +7.88 | +7.53 | +0.72 | 1.91 | 6.26 |
| shellS | 9228 | 20.785 | -4.17 | -4.62 | -5.50 | 0.86 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 6.1 % / MAX 15.4 %; mapF3 RMS 8.0 % / MAX 15.2 %; shell 0 by construction

solve: 1638400 cells (755278 solid), 110 MGCG iters, 13.51 s solve, 1.29 s voxelize, converged=true

![T8r2 tension h=0.2](stressbench-img/T8r2_tension_h0.2.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -3.7 / +0.2 / +9.8 | -1.33 | NaN | 26.23 |
| cellsF3 | -40.5 / -27.0 / -13.8 | 0.03 | +538.58 | 801.29 |
| nearest | -3.7 / +0.2 / +9.8 | -1.33 | NaN | 26.23 |
| painted | -23.9 / -14.6 / -7.0 | 0.28 | +28.04 | 47.12 |
| mapT | -25.4 / -16.0 / -8.8 | 0.37 | +16.12 | 34.12 |
| mapF3 | -41.3 / -29.2 / -16.8 | -0.03 | NaN | 44.57 |
| shell | -7.8 / -7.3 / +7.9 | -4.87 | NaN | 42.20 |
| shellS | -16.9 / -11.3 / -4.2 | -0.34 | NaN | 22.25 |

**bending** reference S1 = 150.436 MPa (axisymmetric Q9, GCI 0.0098 %)

| T8r2 bending h=0.8 (2.5 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 247 | 124.594 | -17.18 | -17.18 | -27.92 | 1.90 | 19.01 |
| cellsF3 | 247 | 70.937 | -52.85 | -52.85 | -56.49 | 3.27 | 35.52 |
| nearest | 9228 | 124.594 | -17.18 | -17.18 | -27.92 | 2.27 | 22.46 |
| painted | 9228 | 103.077 | -31.48 | -31.93 | -33.65 | 1.48 | 21.18 |
| mapT | 9228 | 102.189 | -32.07 | -32.70 | -34.26 | 1.48 | 21.93 |
| mapF3 | 9228 | 66.491 | -55.80 | -56.53 | -59.17 | 3.19 | 36.47 |
| shell | 3076 | 131.422 | -12.64 | -12.98 | -22.51 | 0.98 | 16.30 |
| shellS | 9228 | 114.332 | -24.00 | -24.10 | -26.50 | 0.75 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 7.0 % / MAX 18.6 %; mapF3 RMS 7.9 % / MAX 16.6 %; shell 0 by construction

solve: 36864 cells (12676 solid), 55 MGCG iters, 0.52 s solve, 0.06 s voxelize, converged=true

![T8r2 bending h=0.8](stressbench-img/T8r2_bending_h0.8.png)

| T8r2 bending h=0.4 (5.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 919 | 151.458 | +0.68 | +0.68 | -16.24 | 2.26 | 12.08 |
| cellsF3 | 919 | 101.317 | -32.65 | -32.65 | -39.64 | 3.47 | 21.64 |
| nearest | 9228 | 151.458 | +0.68 | +0.68 | -12.72 | 2.52 | 14.92 |
| painted | 9228 | 123.287 | -18.05 | -18.30 | -22.01 | 3.02 | 12.63 |
| mapT | 9228 | 122.297 | -18.70 | -19.14 | -23.29 | 2.30 | 13.29 |
| mapF3 | 9228 | 89.855 | -40.27 | -40.65 | -43.90 | 2.96 | 25.75 |
| shell | 3076 | 131.985 | -12.27 | -13.97 | -16.70 | 2.81 | 11.03 |
| shellS | 9228 | 128.960 | -14.28 | -14.55 | -19.35 | 2.52 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 5.3 % / MAX 15.4 %; mapF3 RMS 7.6 % / MAX 18.1 %; shell 0 by construction

solve: 294912 cells (96466 solid), 76 MGCG iters, 2.27 s solve, 0.30 s voxelize, converged=true

![T8r2 bending h=0.4](stressbench-img/T8r2_bending_h0.4.png)

| T8r2 bending h=0.2 (10.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 3393 | 160.421 | +6.64 | -2.37 | -13.48 | 4.00 | 9.71 |
| cellsF3 | 3393 | 121.610 | -19.16 | -19.35 | -25.71 | 5.34 | 14.74 |
| nearest | 9228 | 160.421 | +6.64 | +3.54 | -12.54 | 4.04 | 11.62 |
| painted | 9228 | 134.418 | -10.65 | -12.67 | -15.95 | 4.04 | 9.86 |
| mapT | 9228 | 133.008 | -11.59 | -13.55 | -16.74 | 4.04 | 10.33 |
| mapF3 | 9228 | 109.915 | -26.94 | -26.99 | -29.41 | 4.61 | 16.13 |
| shell | 3076 | 158.470 | +5.34 | +2.82 | -10.26 | 2.33 | 7.96 |
| shellS | 9228 | 140.585 | -6.55 | -6.78 | -10.26 | 1.61 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 4.2 % / MAX 14.9 %; mapF3 RMS 5.5 % / MAX 13.4 %; shell 0 by construction

solve: 1638400 cells (755278 solid), 107 MGCG iters, 17.43 s solve, 1.26 s voxelize, converged=true

![T8r2 bending h=0.2](stressbench-img/T8r2_bending_h0.2.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -17.2 / +0.7 / +6.6 | 1.58 | +9.62 | 3.50 |
| cellsF3 | -52.8 / -32.7 / -19.2 | 0.58 | +7.97 | 41.96 |
| nearest | -17.2 / +0.7 / +6.6 | 1.58 | +9.62 | 3.50 |
| painted | -31.5 / -18.0 / -10.6 | 0.86 | -1.58 | 12.69 |
| mapT | -32.1 / -18.7 / -11.6 | 0.91 | -3.47 | 11.47 |
| mapF3 | -55.8 / -40.3 / -26.9 | 0.22 | +54.01 | 138.48 |
| shell | -12.6 / -12.3 / +5.3 | -5.56 | NaN | 50.14 |
| shellS | -24.0 / -14.3 / -6.5 | 0.33 | +23.36 | 40.00 |
