
### T7real (nu = 0.3)

**LC1** reference S1 = 65.897 MPa (axisymmetric Q9, GCI 0.0010 %)

| T7real LC1 h=1 (1.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 63 | 47.118 | -28.50 | -28.50 | -28.50 | 0.15 | 17.93 |
| cellsF3 | 63 | 33.290 | -49.48 | -49.48 | -49.48 | 0.78 | 43.60 |
| nearest | 5955 | 47.118 | -28.50 | -28.50 | -28.50 | 0.70 | 31.98 |
| painted | 5955 | 42.065 | -36.16 | -36.26 | -37.19 | 0.28 | 26.76 |
| mapT | 5955 | 41.771 | -36.61 | -36.72 | -37.66 | 0.28 | 27.33 |
| mapF3 | 5955 | 27.894 | -57.67 | -57.68 | -58.06 | 0.28 | 40.11 |
| shell | 1985 | 51.630 | -21.65 | -21.65 | -23.14 | 0.24 | 25.62 |
| shellS | 5955 | 49.850 | -24.35 | -24.35 | -26.14 | 0.31 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 16.9 % / MAX 27.4 %; mapF3 RMS 14.2 % / MAX 21.7 %; shell 0 by construction

solve: 9216 cells (4560 solid), 50 MGCG iters, 0.41 s solve, 0.06 s voxelize, converged=true

![T7real LC1 h=1](stressbench-img/T7real_LC1_h1.png)

| T7real LC1 h=0.5 (2.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 201 | 65.932 | +0.05 | +0.05 | -6.73 | 0.03 | 20.35 |
| cellsF3 | 201 | 39.560 | -39.97 | -39.97 | -40.13 | 1.06 | 41.66 |
| nearest | 5955 | 65.932 | +0.05 | +0.05 | -0.16 | 0.23 | 14.82 |
| painted | 5955 | 51.553 | -21.77 | -21.93 | -25.39 | 0.56 | 17.72 |
| mapT | 5955 | 49.813 | -24.41 | -24.56 | -26.22 | 0.56 | 19.02 |
| mapF3 | 5955 | 36.655 | -44.38 | -44.38 | -45.97 | 0.56 | 34.63 |
| shell | 1985 | 62.424 | -5.27 | -5.64 | -10.83 | 0.10 | 19.32 |
| shellS | 5955 | 56.330 | -14.52 | -14.73 | -19.23 | 0.17 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 13.9 % / MAX 23.9 %; mapF3 RMS 13.6 % / MAX 21.3 %; shell 0 by construction

solve: 73728 cells (35328 solid), 80 MGCG iters, 2.35 s solve, 0.19 s voxelize, converged=true

![T7real LC1 h=0.5](stressbench-img/T7real_LC1_h0.5.png)

| T7real LC1 h=0.25 (4.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 712 | 64.517 | -2.09 | -2.09 | -5.84 | 0.54 | 9.63 |
| cellsF3 | 712 | 45.781 | -30.53 | -30.53 | -30.85 | 0.62 | 20.80 |
| nearest | 5955 | 64.517 | -2.09 | -2.09 | -5.83 | 0.45 | 8.83 |
| painted | 5955 | 53.736 | -18.45 | -18.46 | -19.33 | 0.33 | 11.19 |
| mapT | 5955 | 52.952 | -19.64 | -19.64 | -20.12 | 0.33 | 11.99 |
| mapF3 | 5955 | 44.696 | -32.17 | -32.17 | -34.21 | 1.12 | 23.52 |
| shell | 1985 | 60.485 | -8.21 | -8.21 | -9.35 | 0.19 | 10.10 |
| shellS | 5955 | 58.470 | -11.27 | -11.27 | -13.78 | 0.33 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 10.2 % / MAX 21.7 %; mapF3 RMS 12.8 % / MAX 20.3 %; shell 0 by construction

solve: 552960 cells (277794 solid), 87 MGCG iters, 9.69 s solve, 0.83 s voxelize, converged=true

![T7real LC1 h=0.25](stressbench-img/T7real_LC1_h0.25.png)

| T7real LC1 h=0.125 (8.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 2668 | 65.606 | -0.44 | -0.97 | -2.51 | 1.52 | 9.19 |
| cellsF3 | 2668 | 54.122 | -17.87 | -17.98 | -18.68 | 0.80 | 14.75 |
| nearest | 5955 | 64.569 | -2.01 | -2.21 | -3.91 | 0.67 | 9.43 |
| painted | 5955 | 58.605 | -11.07 | -11.07 | -11.50 | 0.91 | 7.06 |
| mapT | 5955 | 58.098 | -11.83 | -11.83 | -12.43 | 0.91 | 7.55 |
| mapF3 | 5955 | 52.151 | -20.86 | -20.86 | -21.08 | 0.67 | 14.77 |
| shell | 1985 | 69.296 | +5.16 | +4.86 | +3.02 | 0.38 | 5.32 |
| shellS | 5955 | 64.633 | -1.92 | -3.83 | -5.94 | 0.67 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 8.2 % / MAX 22.1 %; mapF3 RMS 10.1 % / MAX 16.5 %; shell 0 by construction

solve: 4423680 cells (2202870 solid), 157 MGCG iters, 79.76 s solve, 3.86 s voxelize, converged=true

![T7real LC1 h=0.125](stressbench-img/T7real_LC1_h0.125.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -28.5 / +0.1 / -2.1 / -0.4 | NaN | NaN | 4.98 |
| cellsF3 | -49.5 / -40.0 / -30.5 / -17.9 | -0.42 | NaN | 46.23 |
| nearest | -28.5 / +0.1 / -2.1 / -2.0 | NaN | NaN | 0.24 |
| painted | -36.2 / -21.8 / -18.5 / -11.1 | -1.16 | NaN | 24.93 |
| mapT | -36.6 / -24.4 / -19.6 / -11.8 | -0.71 | NaN | 26.58 |
| mapF3 | -57.7 / -44.4 / -32.2 / -20.9 | 0.11 | +123.20 | 227.54 |
| shell | -21.7 / -5.3 / -8.2 / +5.2 | NaN | NaN | 38.15 |
| shellS | -24.4 / -14.5 / -11.3 / -1.9 | -1.53 | NaN | 28.61 |

**LC2** reference S1 = 109.059 MPa (axisymmetric Q9, GCI 0.0014 %)

| T7real LC2 h=1 (1.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 63 | 57.925 | -46.89 | -46.89 | -46.89 | 1.64 | 51.46 |
| cellsF3 | 63 | 42.601 | -60.94 | -60.94 | -60.94 | 0.94 | 78.96 |
| nearest | 5955 | 57.925 | -46.89 | -46.89 | -46.89 | 1.88 | 66.75 |
| painted | 5955 | 51.955 | -52.36 | -52.39 | -55.36 | 0.68 | 37.76 |
| mapT | 5955 | 51.522 | -52.76 | -52.79 | -56.06 | 0.68 | 38.66 |
| mapF3 | 5955 | 32.664 | -70.05 | -70.20 | -72.15 | 0.23 | 48.47 |
| shell | 1985 | 76.913 | -29.48 | -29.60 | -33.24 | 0.32 | 24.59 |
| shellS | 5955 | 71.157 | -34.75 | -34.75 | -36.36 | 0.37 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 10.3 % / MAX 20.4 %; mapF3 RMS 7.0 % / MAX 12.9 %; shell 0 by construction

solve: 9216 cells (4560 solid), 53 MGCG iters, 0.43 s solve, 0.04 s voxelize, converged=true

![T7real LC2 h=1](stressbench-img/T7real_LC2_h1.png)

| T7real LC2 h=0.5 (2.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 201 | 86.218 | -20.94 | -20.94 | -32.00 | 2.57 | 25.91 |
| cellsF3 | 201 | 61.008 | -44.06 | -44.06 | -54.60 | 1.11 | 46.70 |
| nearest | 5955 | 86.218 | -20.94 | -20.94 | -23.17 | 2.86 | 29.69 |
| painted | 5955 | 70.134 | -35.69 | -35.99 | -39.37 | 1.94 | 25.60 |
| mapT | 5955 | 69.502 | -36.27 | -36.52 | -41.09 | 1.94 | 27.26 |
| mapF3 | 5955 | 54.549 | -49.98 | -51.02 | -58.62 | 0.47 | 39.15 |
| shell | 1985 | 96.318 | -11.68 | -11.73 | -18.39 | 0.32 | 20.34 |
| shellS | 5955 | 88.189 | -19.14 | -20.51 | -27.04 | 0.45 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.1 % / MAX 19.3 %; mapF3 RMS 8.2 % / MAX 16.9 %; shell 0 by construction

solve: 73728 cells (35328 solid), 70 MGCG iters, 1.98 s solve, 0.20 s voxelize, converged=true

![T7real LC2 h=0.5](stressbench-img/T7real_LC2_h0.5.png)

| T7real LC2 h=0.25 (4.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 712 | 104.185 | -4.47 | -4.47 | -21.11 | 1.63 | 13.77 |
| cellsF3 | 712 | 75.988 | -30.32 | -30.32 | -32.18 | 2.09 | 28.86 |
| nearest | 5955 | 104.185 | -4.47 | -4.47 | -20.61 | 1.63 | 15.77 |
| painted | 5955 | 85.588 | -21.52 | -21.60 | -23.14 | 0.91 | 14.80 |
| mapT | 5955 | 81.558 | -25.22 | -25.22 | -26.10 | 1.50 | 16.56 |
| mapF3 | 5955 | 73.992 | -32.15 | -32.31 | -43.49 | 0.94 | 26.99 |
| shell | 1985 | 97.868 | -10.26 | -10.28 | -15.38 | 0.80 | 7.85 |
| shellS | 5955 | 94.940 | -12.95 | -12.95 | -17.44 | 0.33 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 6.9 % / MAX 20.5 %; mapF3 RMS 8.6 % / MAX 18.4 %; shell 0 by construction

solve: 552960 cells (277794 solid), 108 MGCG iters, 10.82 s solve, 0.71 s voxelize, converged=true

![T7real LC2 h=0.25](stressbench-img/T7real_LC2_h0.25.png)

| T7real LC2 h=0.125 (8.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 2668 | 105.140 | -3.59 | -4.21 | -15.55 | 3.54 | 10.51 |
| cellsF3 | 2668 | 88.964 | -18.43 | -18.88 | -27.19 | 2.62 | 15.09 |
| nearest | 5955 | 96.691 | -11.34 | -12.85 | -17.19 | 3.00 | 11.42 |
| painted | 5955 | 92.818 | -14.89 | -15.10 | -17.37 | 3.00 | 9.84 |
| mapT | 5955 | 90.490 | -17.03 | -17.37 | -18.85 | 3.00 | 10.89 |
| mapF3 | 5955 | 85.066 | -22.00 | -22.55 | -31.55 | 1.88 | 15.54 |
| shell | 1985 | 113.591 | +4.16 | +4.15 | -9.13 | 0.81 | 4.65 |
| shellS | 5955 | 105.354 | -3.40 | -3.40 | -9.38 | 0.65 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 5.6 % / MAX 17.3 %; mapF3 RMS 6.8 % / MAX 14.6 %; shell 0 by construction

solve: 4423680 cells (2202870 solid), 173 MGCG iters, 73.56 s solve, 3.55 s voxelize, converged=true

![T7real LC2 h=0.125](stressbench-img/T7real_LC2_h0.125.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -46.9 / -20.9 / -4.5 / -3.6 | 4.23 | -3.54 | 0.06 |
| cellsF3 | -60.9 / -44.1 / -30.3 / -18.4 | 0.21 | +58.66 | 118.11 |
| nearest | -46.9 / -20.9 / -4.5 / -11.3 | NaN | NaN | 23.25 |
| painted | -52.4 / -35.7 / -21.5 / -14.9 | 1.10 | -9.06 | 8.56 |
| mapT | -52.8 / -36.3 / -25.2 / -17.0 | 0.43 | +6.39 | 35.28 |
| mapF3 | -70.0 / -50.0 / -32.2 / -22.0 | 0.81 | -8.56 | 21.53 |
| shell | -29.5 / -11.7 / -10.3 / +4.2 | -3.34 | NaN | 41.53 |
| shellS | -34.8 / -19.1 / -12.9 / -3.4 | -0.63 | NaN | 29.65 |

**LC3** reference S1 = 29.831 MPa (axisymmetric Q9, GCI 0.0198 %)

| T7real LC3 h=1 (1.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 63 | 22.311 | -25.21 | -25.21 | -25.21 | 0.66 | 28.89 |
| cellsF3 | 63 | 16.525 | -44.61 | -44.61 | -44.61 | 0.66 | 66.99 |
| nearest | 5955 | 22.311 | -25.21 | -25.21 | -25.21 | 0.16 | 33.03 |
| painted | 5955 | 20.090 | -32.66 | -32.69 | -33.03 | 0.16 | 26.31 |
| mapT | 5955 | 19.612 | -34.26 | -34.28 | -34.84 | 0.16 | 29.51 |
| mapF3 | 5955 | 11.904 | -60.09 | -60.10 | -60.65 | 0.16 | 46.67 |
| shell | 1985 | 32.790 | +9.92 | +9.78 | +0.19 | 0.56 | 18.85 |
| shellS | 5955 | 29.738 | -0.31 | -0.31 | -6.15 | 0.43 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 14.3 % / MAX 23.4 %; mapF3 RMS 11.3 % / MAX 17.4 %; shell 0 by construction

solve: 9216 cells (4560 solid), 48 MGCG iters, 0.38 s solve, 0.03 s voxelize, converged=true

![T7real LC3 h=1](stressbench-img/T7real_LC3_h1.png)

| T7real LC3 h=0.5 (2.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 201 | 29.656 | -0.59 | -0.59 | -1.87 | 0.27 | 11.03 |
| cellsF3 | 201 | 22.104 | -25.90 | -25.90 | -25.98 | 0.83 | 32.74 |
| nearest | 5955 | 29.656 | -0.59 | -0.59 | -0.63 | 0.46 | 15.65 |
| painted | 5955 | 24.562 | -17.66 | -17.69 | -18.25 | 0.33 | 15.40 |
| mapT | 5955 | 24.267 | -18.65 | -18.70 | -19.45 | 0.33 | 17.34 |
| mapF3 | 5955 | 18.180 | -39.06 | -39.55 | -41.02 | 0.33 | 36.26 |
| shell | 1985 | 32.522 | +9.02 | +8.82 | +1.34 | 0.33 | 13.11 |
| shellS | 5955 | 28.870 | -3.22 | -3.59 | -4.53 | 0.07 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 11.1 % / MAX 20.0 %; mapF3 RMS 12.8 % / MAX 20.6 %; shell 0 by construction

solve: 73728 cells (35328 solid), 56 MGCG iters, 1.46 s solve, 0.17 s voxelize, converged=true

![T7real LC3 h=0.5](stressbench-img/T7real_LC3_h0.5.png)

| T7real LC3 h=0.25 (4.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 712 | 31.311 | +4.96 | +4.96 | +0.51 | 0.15 | 7.55 |
| cellsF3 | 712 | 25.638 | -14.06 | -14.06 | -15.32 | 1.15 | 18.16 |
| nearest | 5955 | 31.311 | +4.96 | +4.96 | +0.94 | 0.13 | 6.71 |
| painted | 5955 | 27.809 | -6.78 | -7.12 | -9.03 | 0.65 | 7.17 |
| mapT | 5955 | 27.529 | -7.72 | -8.05 | -9.78 | 0.65 | 8.08 |
| mapF3 | 5955 | 24.095 | -19.23 | -19.85 | -22.37 | 0.65 | 21.55 |
| shell | 1985 | 32.937 | +10.41 | +7.09 | +2.14 | 0.39 | 4.81 |
| shellS | 5955 | 29.703 | -0.43 | -0.43 | -3.15 | 0.13 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.0 % / MAX 19.7 %; mapF3 RMS 10.2 % / MAX 19.1 %; shell 0 by construction

solve: 552960 cells (277794 solid), 88 MGCG iters, 8.35 s solve, 0.69 s voxelize, converged=true

![T7real LC3 h=0.25](stressbench-img/T7real_LC3_h0.25.png)

| T7real LC3 h=0.125 (8.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 2668 | 34.712 | +16.36 | +11.25 | +1.66 | 0.24 | 7.00 |
| cellsF3 | 2668 | 27.574 | -7.57 | -8.21 | -9.40 | 0.83 | 12.46 |
| nearest | 5955 | 32.439 | +8.74 | +8.74 | +0.67 | 0.26 | 7.26 |
| painted | 5955 | 29.742 | -0.30 | -0.30 | -5.34 | 0.26 | 3.84 |
| mapT | 5955 | 29.528 | -1.02 | -1.02 | -5.79 | 0.26 | 4.20 |
| mapF3 | 5955 | 26.727 | -10.41 | -10.56 | -12.41 | 1.31 | 12.12 |
| shell | 1985 | 31.899 | +6.93 | +4.59 | +2.96 | 0.26 | 3.04 |
| shellS | 5955 | 29.936 | +0.35 | +0.35 | -1.43 | 0.26 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 8.3 % / MAX 21.3 %; mapF3 RMS 7.5 % / MAX 13.7 %; shell 0 by construction

solve: 4423680 cells (2202870 solid), 153 MGCG iters, 43.03 s solve, 3.34 s voxelize, converged=true

![T7real LC3 h=0.125](stressbench-img/T7real_LC3_h0.125.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -25.2 / -0.6 / +5.0 / +16.4 | -1.04 | NaN | 29.40 |
| cellsF3 | -44.6 / -25.9 / -14.1 / -7.6 | 0.87 | +0.30 | 10.63 |
| nearest | -25.2 / -0.6 / +5.0 / +8.7 | 0.55 | +16.81 | 9.28 |
| painted | -32.7 / -17.7 / -6.8 / -0.3 | 0.75 | +9.23 | 11.95 |
| mapT | -34.3 / -18.7 / -7.7 / -1.0 | 0.71 | +9.59 | 13.40 |
| mapF3 | -60.1 / -39.1 / -19.2 / -10.4 | 1.17 | -3.33 | 9.87 |
| shell | +9.9 / +9.0 / +10.4 / +6.9 | NaN | NaN | 9.75 |
| shellS | -0.3 / -3.2 / -0.4 / +0.4 | 1.84 | +0.65 | 0.38 |

### T7syn (nu = 0.3)

**LC1** reference S1 = 65.897 MPa (axisymmetric Q9, GCI 0.0010 %)

| T7syn LC1 h=1 (1.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 63 | 44.958 | -31.78 | -31.78 | -31.78 | 0.15 | 38.38 |
| cellsF3 | 63 | 31.823 | -51.71 | -51.71 | -51.71 | 0.78 | 50.61 |
| nearest | 92160 | 44.958 | -31.78 | -31.78 | -31.78 | 0.85 | 40.93 |
| painted | 92160 | 40.351 | -38.77 | -38.88 | -39.79 | 0.28 | 28.46 |
| mapT | 92160 | 40.074 | -39.19 | -39.31 | -40.28 | 0.28 | 29.03 |
| mapF3 | 92160 | 26.842 | -59.27 | -59.28 | -59.59 | 0.28 | 41.15 |
| shell | 30720 | 54.217 | -17.72 | -18.64 | -20.55 | 0.42 | 28.23 |
| shellS | 92160 | 53.576 | -18.70 | -18.90 | -21.18 | 0.41 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 16.6 % / MAX 24.2 %; mapF3 RMS 14.0 % / MAX 19.8 %; shell 0 by construction

solve: 9216 cells (4560 solid), 14 MGCG iters, 0.04 s solve, 0.31 s voxelize, converged=true

![T7syn LC1 h=1](stressbench-img/T7syn_LC1_h1.png)

| T7syn LC1 h=0.5 (2.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 207 | 63.752 | -3.25 | -3.25 | -3.25 | 0.03 | 20.75 |
| cellsF3 | 207 | 37.922 | -42.45 | -42.45 | -42.45 | 1.06 | 38.06 |
| nearest | 92160 | 63.752 | -3.25 | -3.25 | -3.25 | 0.47 | 12.92 |
| painted | 92160 | 49.722 | -24.55 | -25.22 | -26.91 | 0.56 | 18.92 |
| mapT | 92160 | 48.290 | -26.72 | -27.39 | -28.84 | 0.56 | 20.19 |
| mapF3 | 92160 | 35.073 | -46.78 | -47.42 | -48.13 | 0.56 | 35.64 |
| shell | 30720 | 64.940 | -1.45 | -1.67 | -5.92 | 0.21 | 20.27 |
| shellS | 92160 | 64.117 | -2.70 | -2.89 | -6.96 | 0.18 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 13.5 % / MAX 22.3 %; mapF3 RMS 13.5 % / MAX 19.4 %; shell 0 by construction

solve: 73728 cells (35328 solid), 16 MGCG iters, 0.14 s solve, 1.44 s voxelize, converged=true

![T7syn LC1 h=0.5](stressbench-img/T7syn_LC1_h0.5.png)

| T7syn LC1 h=0.25 (4.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 709 | 65.343 | -0.84 | -0.84 | -0.84 | 0.54 | 14.27 |
| cellsF3 | 709 | 45.419 | -31.08 | -31.08 | -31.25 | 0.62 | 26.78 |
| nearest | 92160 | 65.343 | -0.84 | -0.84 | -0.84 | 0.94 | 13.46 |
| painted | 92160 | 55.175 | -16.27 | -16.29 | -17.14 | 0.04 | 11.67 |
| mapT | 92160 | 54.238 | -17.69 | -17.76 | -18.81 | 0.14 | 13.31 |
| mapF3 | 92160 | 44.218 | -32.90 | -33.44 | -34.51 | 1.12 | 25.05 |
| shell | 30720 | 76.234 | +15.69 | +10.73 | +4.33 | 1.70 | 10.96 |
| shellS | 92160 | 71.838 | +9.02 | +8.82 | +4.80 | 0.55 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 9.2 % / MAX 18.1 %; mapF3 RMS 12.4 % / MAX 18.2 %; shell 0 by construction

solve: 552960 cells (277776 solid), 22 MGCG iters, 0.90 s solve, 6.77 s voxelize, converged=true

![T7syn LC1 h=0.25](stressbench-img/T7syn_LC1_h0.25.png)

| T7syn LC1 h=0.125 (8.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 2685 | 65.204 | -1.05 | -1.05 | -3.60 | 1.52 | 6.65 |
| cellsF3 | 2685 | 54.370 | -17.49 | -17.49 | -18.55 | 0.42 | 13.05 |
| nearest | 92160 | 65.204 | -1.05 | -1.05 | -2.95 | 1.89 | 6.55 |
| painted | 92160 | 59.005 | -10.46 | -10.50 | -11.02 | 0.71 | 6.23 |
| mapT | 92160 | 58.500 | -11.22 | -11.32 | -12.00 | 0.91 | 6.76 |
| mapF3 | 92160 | 52.707 | -20.02 | -20.30 | -20.96 | 0.27 | 14.21 |
| shell | 30720 | 76.591 | +16.23 | +14.33 | +8.44 | 0.53 | 6.14 |
| shellS | 92160 | 75.222 | +14.15 | +12.53 | +6.30 | 0.47 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 6.1 % / MAX 15.6 %; mapF3 RMS 8.9 % / MAX 12.8 %; shell 0 by construction

solve: 4423680 cells (2203800 solid), 31 MGCG iters, 6.90 s solve, 33.16 s voxelize, converged=true

![T7syn LC1 h=0.125](stressbench-img/T7syn_LC1_h0.125.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -31.8 / -3.3 / -0.8 / -1.1 | NaN | NaN | 0.64 |
| cellsF3 | -51.7 / -42.5 / -31.1 / -17.5 | -0.26 | NaN | 49.39 |
| nearest | -31.8 / -3.3 / -0.8 / -1.1 | NaN | NaN | 0.64 |
| painted | -38.8 / -24.5 / -16.3 / -10.5 | 0.51 | +3.26 | 19.15 |
| mapT | -39.2 / -26.7 / -17.7 / -11.2 | 0.48 | +5.13 | 23.03 |
| mapF3 | -59.3 / -46.8 / -32.9 / -20.0 | 0.11 | +146.60 | 260.38 |
| shell | -17.7 / -1.5 / +15.7 / +16.2 | 4.99 | +16.25 | 0.02 |
| shellS | -18.7 / -2.7 / +9.0 / +14.2 | 1.19 | +18.16 | 4.39 |

**LC2** reference S1 = 109.059 MPa (axisymmetric Q9, GCI 0.0014 %)

| T7syn LC2 h=1 (1.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 63 | 57.915 | -46.90 | -46.90 | -46.90 | 1.63 | 51.46 |
| cellsF3 | 63 | 42.601 | -60.94 | -60.94 | -60.94 | 0.94 | 78.96 |
| nearest | 92160 | 57.915 | -46.90 | -46.90 | -46.90 | 1.95 | 66.27 |
| painted | 92160 | 51.947 | -52.37 | -52.79 | -54.44 | 0.67 | 37.76 |
| mapT | 92160 | 51.512 | -52.77 | -53.21 | -54.92 | 0.67 | 38.66 |
| mapF3 | 92160 | 32.758 | -69.96 | -70.63 | -72.24 | 0.23 | 48.47 |
| shell | 30720 | 81.347 | -25.41 | -26.40 | -29.46 | 0.40 | 27.74 |
| shellS | 92160 | 80.843 | -25.87 | -26.72 | -29.81 | 0.39 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 10.1 % / MAX 18.7 %; mapF3 RMS 6.9 % / MAX 12.0 %; shell 0 by construction

solve: 9216 cells (4560 solid), 59 MGCG iters, 0.13 s solve, 0.28 s voxelize, converged=true

![T7syn LC2 h=1](stressbench-img/T7syn_LC2_h1.png)

| T7syn LC2 h=0.5 (2.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 207 | 86.275 | -20.89 | -20.89 | -31.95 | 2.56 | 25.85 |
| cellsF3 | 207 | 61.066 | -44.01 | -44.01 | -54.56 | 1.10 | 46.66 |
| nearest | 92160 | 86.275 | -20.89 | -20.89 | -20.89 | 3.04 | 30.01 |
| painted | 92160 | 70.327 | -35.51 | -36.45 | -38.61 | 2.09 | 25.56 |
| mapT | 92160 | 69.669 | -36.12 | -37.07 | -39.80 | 2.09 | 27.21 |
| mapF3 | 92160 | 55.289 | -49.30 | -52.61 | -59.06 | 0.46 | 39.10 |
| shell | 30720 | 107.787 | -1.17 | -4.10 | -17.18 | 0.32 | 21.17 |
| shellS | 92160 | 106.305 | -2.52 | -5.07 | -18.18 | 0.28 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 8.8 % / MAX 16.7 %; mapF3 RMS 8.1 % / MAX 15.8 %; shell 0 by construction

solve: 73728 cells (35328 solid), 65 MGCG iters, 0.46 s solve, 1.25 s voxelize, converged=true

![T7syn LC2 h=0.5](stressbench-img/T7syn_LC2_h0.5.png)

| T7syn LC2 h=0.25 (4.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 709 | 105.766 | -3.02 | -3.02 | -19.53 | 1.61 | 12.97 |
| cellsF3 | 709 | 76.079 | -30.24 | -30.24 | -31.93 | 2.10 | 28.71 |
| nearest | 92160 | 105.766 | -3.02 | -3.02 | -16.70 | 2.21 | 15.96 |
| painted | 92160 | 88.863 | -18.52 | -19.31 | -22.90 | 0.94 | 13.98 |
| mapT | 92160 | 84.324 | -22.68 | -23.09 | -25.41 | 1.26 | 15.83 |
| mapF3 | 92160 | 74.204 | -31.96 | -34.03 | -43.27 | 0.92 | 26.84 |
| shell | 30720 | 119.478 | +9.55 | +6.47 | -8.72 | 1.17 | 11.30 |
| shellS | 92160 | 117.523 | +7.76 | +4.86 | -10.08 | 0.98 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 6.2 % / MAX 17.3 %; mapF3 RMS 8.3 % / MAX 16.2 %; shell 0 by construction

solve: 552960 cells (277776 solid), 101 MGCG iters, 2.88 s solve, 6.18 s voxelize, converged=true

![T7syn LC2 h=0.25](stressbench-img/T7syn_LC2_h0.25.png)

| T7syn LC2 h=0.125 (8.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 2685 | 108.176 | -0.81 | -5.58 | -15.32 | 5.67 | 10.32 |
| cellsF3 | 2685 | 88.632 | -18.73 | -18.88 | -27.22 | 2.58 | 14.99 |
| nearest | 92160 | 108.176 | -0.81 | -5.58 | -13.35 | 5.72 | 11.87 |
| painted | 92160 | 95.790 | -12.17 | -13.67 | -16.88 | 2.52 | 9.54 |
| mapT | 92160 | 93.298 | -14.45 | -15.66 | -18.33 | 0.85 | 10.54 |
| mapF3 | 92160 | 86.761 | -20.45 | -21.81 | -31.12 | 0.85 | 15.36 |
| shell | 30720 | 128.321 | +17.66 | +10.87 | -4.66 | 0.25 | 6.79 |
| shellS | 92160 | 125.822 | +15.37 | +8.98 | -5.68 | 0.07 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 4.1 % / MAX 15.1 %; mapF3 RMS 6.0 % / MAX 11.3 %; shell 0 by construction

solve: 4423680 cells (2203800 solid), 135 MGCG iters, 26.24 s solve, 32.81 s voxelize, converged=true

![T7syn LC2 h=0.125](stressbench-img/T7syn_LC2_h0.125.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -46.9 / -20.9 / -3.0 / -0.8 | 3.02 | -0.50 | 0.39 |
| cellsF3 | -60.9 / -44.0 / -30.2 / -18.7 | 0.26 | +40.03 | 90.37 |
| nearest | -46.9 / -20.9 / -3.0 / -0.8 | 3.02 | -0.50 | 0.39 |
| painted | -52.4 / -35.5 / -18.5 / -12.2 | 1.42 | -8.38 | 5.39 |
| mapT | -52.8 / -36.1 / -22.7 / -14.5 | 0.71 | -1.45 | 18.99 |
| mapF3 | -70.0 / -49.3 / -32.0 / -20.4 | 0.59 | +2.29 | 35.73 |
| shell | -25.4 / -1.2 / +9.6 / +17.7 | 0.40 | +42.85 | 26.76 |
| shellS | -25.9 / -2.5 / +7.8 / +15.4 | 0.43 | +37.01 | 23.44 |

**LC3** reference S1 = 29.831 MPa (axisymmetric Q9, GCI 0.0198 %)

| T7syn LC3 h=1 (1.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 63 | 22.311 | -25.21 | -25.21 | -25.21 | 0.66 | 33.31 |
| cellsF3 | 63 | 16.525 | -44.61 | -44.61 | -44.61 | 0.66 | 54.83 |
| nearest | 92160 | 22.311 | -25.21 | -25.21 | -25.43 | 0.16 | 19.35 |
| painted | 92160 | 20.071 | -32.72 | -32.84 | -34.26 | 0.16 | 26.26 |
| mapT | 92160 | 19.605 | -34.28 | -34.66 | -36.30 | 0.16 | 29.41 |
| mapF3 | 92160 | 11.909 | -60.08 | -60.39 | -61.41 | 0.16 | 46.63 |
| shell | 30720 | 35.888 | +20.30 | +16.35 | +2.54 | 0.54 | 20.57 |
| shellS | 92160 | 34.908 | +17.02 | +14.73 | +1.18 | 0.52 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 14.0 % / MAX 20.8 %; mapF3 RMS 11.1 % / MAX 16.1 %; shell 0 by construction

solve: 9216 cells (4560 solid), 23 MGCG iters, 0.08 s solve, 0.29 s voxelize, converged=true

![T7syn LC3 h=1](stressbench-img/T7syn_LC3_h1.png)

| T7syn LC3 h=0.5 (2.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 207 | 29.677 | -0.52 | -0.52 | -0.52 | 0.27 | 11.03 |
| cellsF3 | 207 | 22.116 | -25.86 | -25.86 | -25.86 | 0.83 | 32.76 |
| nearest | 92160 | 29.677 | -0.52 | -0.52 | -0.52 | 0.70 | 15.61 |
| painted | 92160 | 24.604 | -17.52 | -17.71 | -19.30 | 0.33 | 15.32 |
| mapT | 92160 | 24.319 | -18.48 | -18.87 | -20.89 | 0.33 | 17.26 |
| mapF3 | 92160 | 18.202 | -38.98 | -40.51 | -42.35 | 0.33 | 36.24 |
| shell | 30720 | 37.131 | +24.47 | +18.70 | +6.79 | 0.49 | 13.24 |
| shellS | 92160 | 35.053 | +17.51 | +14.18 | +5.06 | 0.46 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 10.3 % / MAX 19.4 %; mapF3 RMS 12.6 % / MAX 19.3 %; shell 0 by construction

solve: 73728 cells (35328 solid), 26 MGCG iters, 0.45 s solve, 1.33 s voxelize, converged=true

![T7syn LC3 h=0.5](stressbench-img/T7syn_LC3_h0.5.png)

| T7syn LC3 h=0.25 (4.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 709 | 31.651 | +6.10 | +6.10 | +3.21 | 0.15 | 7.94 |
| cellsF3 | 709 | 25.405 | -14.84 | -14.84 | -14.89 | 1.15 | 21.83 |
| nearest | 92160 | 31.651 | +6.10 | +6.10 | +3.21 | 0.33 | 15.52 |
| painted | 92160 | 27.874 | -6.56 | -7.00 | -8.33 | 0.33 | 6.47 |
| mapT | 92160 | 27.654 | -7.30 | -7.88 | -9.60 | 0.33 | 7.35 |
| mapF3 | 92160 | 24.107 | -19.19 | -20.88 | -23.49 | 0.65 | 20.84 |
| shell | 30720 | 34.681 | +16.26 | +13.90 | +9.35 | 1.08 | 7.13 |
| shellS | 92160 | 33.740 | +13.10 | +11.38 | +8.10 | 1.01 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 7.3 % / MAX 14.8 %; mapF3 RMS 9.3 % / MAX 16.4 %; shell 0 by construction

solve: 552960 cells (277776 solid), 35 MGCG iters, 1.97 s solve, 6.33 s voxelize, converged=true

![T7syn LC3 h=0.25](stressbench-img/T7syn_LC3_h0.25.png)

| T7syn LC3 h=0.125 (8.0 c/r_f) | n | max | err % | p99.9 err % | p99 err % | loc err (cells) | path-L2 % |
|---|---|---|---|---|---|---|---|
| cells | 2685 | 35.015 | +17.38 | +17.38 | +1.75 | 0.80 | 6.75 |
| cellsF3 | 2685 | 27.173 | -8.91 | -8.91 | -9.82 | 0.84 | 11.43 |
| nearest | 92160 | 35.015 | +17.38 | +17.38 | +5.79 | 0.33 | 8.50 |
| painted | 92160 | 30.497 | +2.23 | +1.09 | -3.37 | 0.33 | 4.02 |
| mapT | 92160 | 30.179 | +1.16 | +0.17 | -3.73 | 0.33 | 4.34 |
| mapF3 | 92160 | 26.640 | -10.70 | -10.98 | -12.03 | 1.31 | 12.32 |
| shell | 30720 | 35.068 | +17.55 | +15.84 | +8.34 | 0.39 | 4.57 |
| shellS | 92160 | 34.577 | +15.91 | +13.55 | +5.85 | 0.46 | NaN |

traction residual ‖σ·n‖/σ_ref on the fillet: mapT RMS 5.7 % / MAX 16.0 %; mapF3 RMS 5.0 % / MAX 9.1 %; shell 0 by construction

solve: 4423680 cells (2203800 solid), 52 MGCG iters, 15.11 s solve, 35.12 s voxelize, converged=true

![T7syn LC3 h=0.125](stressbench-img/T7syn_LC3_h0.125.png)

| method | errors coarse→fine (%) | observed p | Richardson limit err % | GCI % |
|---|---|---|---|---|
| cells | -25.2 / -0.5 / +6.1 / +17.4 | -0.77 | NaN | 28.82 |
| cellsF3 | -44.6 / -25.9 / -14.8 / -8.9 | 0.90 | -2.02 | 9.46 |
| nearest | -25.2 / -0.5 / +6.1 / +17.4 | -0.77 | NaN | 28.82 |
| painted | -32.7 / -17.5 / -6.6 / +2.2 | 0.32 | +37.88 | 43.59 |
| mapT | -34.3 / -18.5 / -7.3 / +1.2 | 0.40 | +27.49 | 32.52 |
| mapF3 | -60.1 / -39.0 / -19.2 / -10.7 | 1.22 | -4.32 | 8.93 |
| shell | +20.3 / +24.5 / +16.3 / +17.6 | NaN | NaN | 3.31 |
| shellS | +17.0 / +17.5 / +13.1 / +15.9 | NaN | NaN | 7.26 |
