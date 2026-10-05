
### Grooved shaft (Stefan's Ansys case): Ø12 × 50, groove r 0.5 at x = 25, steel, fixed x = 0, three load cases on x = 50

#### Reference: axisymmetric-harmonic Q9 ladder (exact arcs, levels 0…4, r = 2)

Peak over the groove arc (θ swept for bending). Richardson on the three finest rungs; GCI with Fs = 1.25.

LC1 bending: 100 N +Y on x = 50 (148.0 s)

| level | elements | DOF | σ₁ max | von Mises max | σ₁ at (r, z, θ°) |
|---|---|---|---|---|---|
| 0 | 186 | 2330 | 46.4491 | 41.4930 | (5.5003, 24.9836, 180.0) |
| 1 | 744 | 9124 | 46.1775 | 41.7610 | (5.5002, 24.9864, 180.0) |
| 2 | 2976 | 36104 | 46.0902 | 41.8387 | (5.5002, 24.9877, 180.0) |
| 3 | 11904 | 143632 | 46.0649 | 41.8590 | (5.5001, 24.9884, 180.0) |
| 4 | 47616 | 572960 | 46.0585 | 41.8646 | (5.5001, 24.9884, 180.0) |

σ₁ p=1.99 f_ext=46.0563 GCI=0.006% asym=1.000; von Mises p=1.84 f_ext=41.8668 GCI=0.007% asym=1.000

LC2 tension: −100 MPa pressure on x = 50 (11 309.7 N) (67.3 s)

| level | elements | DOF | σ₁ max | von Mises max | σ₁ at (r, z, θ°) |
|---|---|---|---|---|---|
| 0 | 186 | 1568 | 320.7298 | 286.4794 | (5.5000, 25.0000, 0.0) |
| 1 | 744 | 6112 | 318.7867 | 288.2174 | (5.5000, 25.0000, 0.0) |
| 2 | 2976 | 24128 | 318.1656 | 288.7506 | (5.5000, 25.0000, 0.0) |
| 3 | 11904 | 95872 | 317.9959 | 288.9000 | (5.5000, 25.0000, 0.0) |
| 4 | 47616 | 382208 | 317.9518 | 288.9396 | (5.5000, 25.0000, 0.0) |

σ₁ p=1.94 f_ext=317.9364 GCI=0.006% asym=1.000; von Mises p=1.92 f_ext=288.9539 GCI=0.006% asym=1.000

LC3 torsion: 5000 N·mm about x on x = 50 (17.6 s)

| level | elements | DOF | σ₁ max | von Mises max | σ₁ at (r, z, θ°) |
|---|---|---|---|---|---|
| 0 | 186 | 762 | 32.3114 | 55.9650 | (5.5000, 25.0055, 0.0) |
| 1 | 744 | 3012 | 32.3233 | 55.9855 | (5.5000, 25.0027, 0.0) |
| 2 | 2976 | 11976 | 32.3263 | 55.9909 | (5.5000, 25.0014, 0.0) |
| 3 | 11904 | 47760 | 32.3271 | 55.9922 | (5.5000, 24.9993, 0.0) |
| 4 | 47616 | 190752 | 32.3273 | 55.9926 | (5.5000, 25.0003, 0.0) |

σ₁ p=2.00 f_ext=32.3274 GCI=0.000% asym=1.000; von Mises p=2.00 f_ext=55.9927 GCI=0.000% asym=1.000

#### Reference vs Ansys (MPa; Ansys error vs the reference in brackets)

| load case | ref von Mises (GCI) | hex 2 mm | tet 1.5 / 0.2 mm | ref σ₁ (GCI) | hex 2 mm | tet 1.5 / 0.2 mm | net nominal | Kt (σ₁) |
|---|---|---|---|---|---|---|---|---|
| LC1 | **41.867** (±0.007 %) | 42.626 (+1.81) | 40.978 (-2.12) | **46.056** (±0.006 %) | 56.021 (+21.64) | 45.487 (-1.24) | 19.132 | 2.407 |
| LC2 | **288.954** (±0.006 %) | 293.850 (+1.69) | 289.060 (+0.04) | **317.936** (±0.006 %) | 326.500 (+2.69) | 319.720 (+0.56) | 119.008 | 2.672 |
| LC3 | **55.993** (±0.000 %) | 57.608 (+2.88) | 56.141 (+0.26) | **32.327** (±0.000 %) | 33.260 (+2.88) | 32.423 (+0.30) | 19.132 | 1.690 |

Working mesh: 74873 triangles, 4608 on the groove.

#### LC1 bending: 100 N +Y on x = 50 — ladder at the app grid

Peak von Mises over the groove, MPa (signed error vs the reference 41.867, %). u = displacement error at the probe vs the reference (%).

| h (mm) | cells / groove r | solid cells | MG it | solve s | u % | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

σ₁, same solves (reference 46.056):

| h | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|

Hot-spot location per reader (arc from the root across the groove, mm; angle φ = atan2(z, y)). Reference: root, θ = 180° (von Mises peak; equal at θ + 180°).

| h | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|

#### LC2 tension: −100 MPa pressure on x = 50 (11 309.7 N) — ladder at the app grid

Peak von Mises over the groove, MPa (signed error vs the reference 288.954, %). u = displacement error at the probe vs the reference (%).

| h (mm) | cells / groove r | solid cells | MG it | solve s | u % | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

σ₁, same solves (reference 317.936):

| h | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|

Hot-spot location per reader (arc from the root across the groove, mm; angle φ = atan2(z, y)). Reference: root, θ = 0° (von Mises peak; any θ).

| h | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|

#### LC3 torsion: 5000 N·mm about x on x = 50 — ladder at the app grid

Peak von Mises over the groove, MPa (signed error vs the reference 55.993, %). u = displacement error at the probe vs the reference (%).

| h (mm) | cells / groove r | solid cells | MG it | solve s | u % | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|

σ₁, same solves (reference 32.327):

| h | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|

Hot-spot location per reader (arc from the root across the groove, mm; angle φ = atan2(z, y)). Reference: root, θ = 0° (von Mises peak; any θ).

| h | cells | nearest | painted | mapT | shell | shellS | A1u | A1eq |
|---|---|---|---|---|---|---|---|---|

#### LC1 bending: 100 N +Y on x = 50 — placements at driver h = 0.5 mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)

Peak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices. The app's grid at this h is offset (0, 0, 0).

| placement | global painted | global shellS | global A1u | global A1eq | box cells | box painted | box shell | box shellS | box A1u | box A1eq | covered | at verts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | -53.3 | -44.3 | -60.9 | -61.6 | +0.7 | -20.7 | -13.8 | -20.7 | -4.3 | -4.3 | -0.1 | -0.1 |
| offset (0.5, 0, 0) h | -58.8 | -38.5 | -55.7 | -64.2 | +1.8 | -19.9 | -13.0 | -20.0 | -3.5 | -3.5 | -0.1 | -0.1 |
| offset (0, 0.5, 0) h | -55.8 | -58.3 | -67.7 | -68.3 | -0.5 | -21.7 | -15.1 | -21.9 | -5.7 | -5.7 | -0.1 | -0.1 |
| offset (0, 0, 0.5) h | -53.4 | -44.6 | -61.2 | -62.0 | +0.3 | -21.0 | -14.2 | -21.0 | -4.7 | -4.7 | -0.1 | -0.1 |
| offset (0.25, 0.25, 0.25) h | -51.4 | -51.6 | -65.7 | -66.5 | +0.6 | -20.8 | -13.9 | -20.7 | -4.4 | -4.4 | -0.1 | -0.1 |
| offset (0.5, 0.5, 0.5) h | -55.8 | -44.3 | -64.5 | -68.2 | +1.3 | -20.3 | -13.4 | -20.3 | -3.8 | -3.8 | -0.1 | -0.1 |
| offset (0.75, 0.5, 0.25) h | -54.3 | -52.9 | -66.1 | -66.6 | +0.2 | -21.1 | -14.3 | -21.1 | -4.8 | -4.8 | -0.1 | -0.1 |
| offset (0.125, 0.625, 0.375) h | -54.4 | -55.6 | -67.2 | -67.2 | +6.8 | -23.0 | -18.2 | -25.1 | -9.8 | -9.8 | -0.1 | -0.1 |
| X 10° (about the shaft axis) | -53.4 | -45.0 | -61.4 | -61.9 | +2.8 | -19.3 | -15.2 | -21.9 | -5.8 | -5.8 | -0.1 | -0.1 |
| X 22.5° (about the shaft axis) | -53.4 | -47.8 | -63.6 | -63.9 | +2.7 | -18.5 | -19.3 | -25.8 | -7.2 | -7.2 | -0.1 | -0.1 |
| X 45° (about the shaft axis) | -53.2 | -57.3 | -68.1 | -66.9 | -1.1 | -20.3 | -20.1 | -26.6 | -9.4 | -9.4 | -0.1 | -0.1 |
| Z 10° (axis tilted in plane) | -52.0 | -51.9 | -65.4 | -68.7 | +8.4 | -20.8 | -15.6 | -24.5 | -9.1 | -9.1 | -0.1 | -0.1 |
| Z 30° (axis tilted in plane) | -55.7 | -53.4 | -65.9 | -65.4 | +11.0 | -22.0 | -11.5 | -23.8 | -8.3 | -8.3 | -0.1 | -0.1 |
| Y 45° (axis tilted) | -59.5 | -50.0 | -66.1 | -66.5 | +8.0 | -22.6 | -14.7 | -22.0 | -4.7 | -4.7 | -0.1 | -0.1 |
| 37° about (1,2,3) | -54.2 | -49.1 | -62.9 | -67.0 | +8.8 | -23.8 | -12.6 | -22.5 | -3.8 | -3.8 | -0.1 | -0.1 |
| **min** | -59.5 | -58.3 | -68.1 | -68.7 | -1.1 | -23.8 | -20.1 | -26.6 | -9.8 | -9.8 | -0.1 | -0.1 |
| **max** | -51.4 | -38.5 | -55.7 | -61.6 | +11.0 | -18.5 | -11.5 | -20.0 | -3.5 | -3.5 | -0.1 | -0.1 |
| **mean** | -54.6 | -49.7 | -64.2 | -65.7 | +3.5 | -21.0 | -15.0 | -22.5 | -6.0 | -6.0 | -0.1 | -0.1 |
| **std** | +2.2 | +5.6 | +3.3 | +2.4 | +4.0 | +1.4 | +2.4 | +2.1 | +2.2 | +2.2 | +0.0 | +0.0 |
| **range (max−min)** | 8.1 | 19.8 | 12.3 | 7.0 | 12.1 | 5.3 | 8.6 | 6.6 | 6.3 | 6.3 | 0.0 | 0.0 |

#### LC2 tension: −100 MPa pressure on x = 50 (11 309.7 N) — placements at driver h = 0.5 mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)

Peak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices. The app's grid at this h is offset (0, 0, 0).

| placement | global painted | global shellS | global A1u | global A1eq | box cells | box painted | box shell | box shellS | box A1u | box A1eq | covered | at verts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | -49.4 | -43.8 | -59.8 | -59.8 | +5.9 | -15.0 | -11.4 | -17.6 | -0.3 | -0.3 | -0.0 | -0.0 |
| offset (0.5, 0, 0) h | -55.4 | -34.8 | -57.0 | -63.0 | +6.0 | -14.8 | -11.5 | -17.7 | -0.5 | -0.5 | -0.0 | -0.0 |
| offset (0, 0.5, 0) h | -49.3 | -45.5 | -61.1 | -61.1 | +2.9 | -17.3 | -14.1 | -20.1 | -3.3 | -3.3 | -0.0 | -0.0 |
| offset (0, 0, 0.5) h | -47.7 | -43.8 | -60.2 | -60.2 | +6.2 | -14.7 | -11.3 | -17.5 | -0.2 | -0.2 | -0.0 | -0.0 |
| offset (0.25, 0.25, 0.25) h | -49.2 | -49.9 | -65.9 | -65.9 | +2.3 | -17.6 | -19.3 | -25.1 | -5.9 | -5.9 | -0.0 | -0.0 |
| offset (0.5, 0.5, 0.5) h | -53.8 | -36.5 | -65.7 | -65.7 | +2.7 | -17.3 | -14.9 | -20.8 | -4.2 | -4.2 | -0.0 | -0.0 |
| offset (0.75, 0.5, 0.25) h | -50.7 | -49.0 | -65.5 | -65.5 | +2.2 | -17.8 | -14.6 | -20.6 | -3.9 | -3.9 | -0.0 | -0.0 |
| offset (0.125, 0.625, 0.375) h | -49.9 | -52.7 | -65.2 | -65.2 | +12.4 | -18.6 | -14.7 | -21.3 | -6.2 | -6.2 | -0.0 | -0.0 |
| X 10° (about the shaft axis) | -50.6 | -45.2 | -60.8 | -60.8 | +3.3 | -17.0 | -13.7 | -19.7 | -2.9 | -2.9 | -0.0 | -0.0 |
| X 22.5° (about the shaft axis) | -50.6 | -45.3 | -60.8 | -60.8 | +3.2 | -17.1 | -13.7 | -19.7 | -2.9 | -2.9 | -0.0 | -0.0 |
| X 45° (about the shaft axis) | -50.7 | -45.3 | -60.8 | -60.8 | +3.2 | -17.2 | -13.8 | -19.8 | -3.0 | -3.0 | -0.0 | -0.0 |
| Z 10° (axis tilted in plane) | -50.8 | -39.4 | -58.3 | -63.8 | +18.2 | -18.1 | -13.5 | -23.3 | -5.8 | -5.8 | -0.0 | -0.0 |
| Z 30° (axis tilted in plane) | -51.8 | -46.4 | -63.4 | -64.5 | +13.2 | -18.5 | -6.1 | -21.9 | -4.5 | -4.5 | -0.0 | -0.0 |
| Y 45° (axis tilted) | -49.9 | -44.8 | -60.6 | -64.2 | +24.9 | -17.7 | -9.7 | -21.0 | -2.5 | -2.5 | -0.0 | -0.0 |
| 37° about (1,2,3) | -51.9 | -46.5 | -62.9 | -65.1 | +20.9 | -19.9 | -8.9 | -22.4 | -4.5 | -4.5 | -0.0 | -0.0 |
| **min** | -55.4 | -52.7 | -65.9 | -65.9 | +2.2 | -19.9 | -19.3 | -25.1 | -6.2 | -6.2 | -0.0 | -0.0 |
| **max** | -47.7 | -34.8 | -57.0 | -59.8 | +24.9 | -14.7 | -6.1 | -17.5 | -0.2 | -0.2 | -0.0 | -0.0 |
| **mean** | -50.8 | -44.6 | -61.9 | -63.1 | +8.5 | -17.2 | -12.7 | -20.6 | -3.4 | -3.4 | -0.0 | -0.0 |
| **std** | +1.9 | +4.7 | +2.8 | +2.3 | +7.6 | +1.4 | +3.1 | +2.1 | +2.0 | +2.0 | +0.0 | +0.0 |
| **range (max−min)** | 7.7 | 17.9 | 8.9 | 6.1 | 22.7 | 5.2 | 13.2 | 7.6 | 6.0 | 6.0 | 0.0 | 0.0 |

#### LC3 torsion: 5000 N·mm about x on x = 50 — placements at driver h = 0.5 mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)

Peak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices. The app's grid at this h is offset (0, 0, 0).

| placement | global painted | global shellS | global A1u | global A1eq | box cells | box painted | box shell | box shellS | box A1u | box A1eq | covered | at verts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | -34.9 | -24.6 | -29.7 | -38.0 | +0.7 | -8.0 | -0.8 | -6.4 | -1.7 | -1.7 | -0.0 | -0.0 |
| offset (0.5, 0, 0) h | -42.7 | -9.2 | -26.7 | -38.9 | +0.6 | -8.1 | -0.9 | -6.5 | -1.8 | -1.8 | -0.0 | -0.0 |
| offset (0, 0.5, 0) h | -34.6 | -23.5 | -25.5 | -35.5 | +0.1 | -8.6 | -1.5 | -6.1 | -2.0 | -2.0 | -0.0 | -0.0 |
| offset (0, 0, 0.5) h | -34.6 | -23.5 | -25.5 | -35.5 | +0.1 | -8.6 | -1.5 | -6.2 | -2.0 | -2.0 | -0.0 | -0.0 |
| offset (0.25, 0.25, 0.25) h | -35.5 | -28.3 | -21.7 | -35.0 | -0.6 | -9.2 | -2.2 | -6.9 | -2.8 | -2.8 | -0.0 | -0.0 |
| offset (0.5, 0.5, 0.5) h | -40.5 | -10.4 | -22.9 | -41.5 | +0.4 | -8.3 | -1.2 | -6.4 | -2.1 | -2.1 | -0.0 | -0.0 |
| offset (0.75, 0.5, 0.25) h | -37.8 | -25.3 | -19.3 | -35.0 | -0.3 | -8.9 | -2.0 | -6.4 | -2.2 | -2.2 | -0.0 | -0.0 |
| offset (0.125, 0.625, 0.375) h | -34.0 | -26.1 | -20.7 | -34.9 | +6.6 | -10.4 | -3.0 | -7.2 | -1.3 | -1.3 | -0.0 | -0.0 |
| X 10° (about the shaft axis) | -34.9 | -24.6 | -29.7 | -38.0 | +0.6 | -8.0 | -0.8 | -6.4 | -1.7 | -1.7 | -0.0 | -0.0 |
| X 22.5° (about the shaft axis) | -34.9 | -24.6 | -29.7 | -38.0 | +0.7 | -8.0 | -0.8 | -6.4 | -1.7 | -1.7 | -0.0 | -0.0 |
| X 45° (about the shaft axis) | -34.9 | -24.6 | -29.7 | -38.0 | +0.7 | -8.0 | -0.8 | -6.4 | -1.7 | -1.7 | -0.0 | -0.0 |
| Z 10° (axis tilted in plane) | -35.2 | -18.3 | -25.9 | -38.2 | +1.3 | -10.8 | +0.1 | -7.6 | -1.8 | -1.8 | -0.0 | -0.0 |
| Z 30° (axis tilted in plane) | -38.4 | -27.0 | -25.1 | -38.0 | +4.7 | -10.0 | -0.8 | -8.1 | -3.6 | -3.6 | -0.0 | -0.0 |
| Y 45° (axis tilted) | -38.3 | -24.6 | -21.9 | -37.7 | +5.5 | -11.3 | -3.5 | -10.0 | -4.5 | -4.5 | -0.0 | -0.0 |
| 37° about (1,2,3) | -37.9 | -26.3 | -23.5 | -31.3 | +1.4 | -11.5 | -4.1 | -8.7 | -2.4 | -2.4 | -0.0 | -0.0 |
| **min** | -42.7 | -28.3 | -29.7 | -41.5 | -0.6 | -11.5 | -4.1 | -10.0 | -4.5 | -4.5 | -0.0 | -0.0 |
| **max** | -34.0 | -9.2 | -19.3 | -31.3 | +6.6 | -8.0 | +0.1 | -6.1 | -1.3 | -1.3 | -0.0 | -0.0 |
| **mean** | -36.6 | -22.7 | -25.2 | -36.9 | +1.5 | -9.2 | -1.6 | -7.1 | -2.2 | -2.2 | -0.0 | -0.0 |
| **std** | +2.6 | +5.7 | +3.5 | +2.4 | +2.2 | +1.3 | +1.2 | +1.1 | +0.8 | +0.8 | +0.0 | +0.0 |
| **range (max−min)** | 8.7 | 19.2 | 10.4 | 10.2 | 7.2 | 3.5 | 4.1 | 3.9 | 3.2 | 3.2 | 0.0 | 0.0 |

#### LC1 bending: 100 N +Y on x = 50 — placements at driver h = 0.25 mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)

Peak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices. The app's grid at this h is offset (0, 0, 0).

| placement | global painted | global shellS | global A1u | global A1eq | box cells | box painted | box shell | box shellS | box A1u | box A1eq | covered | at verts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | -35.0 | -29.4 | -39.6 | -39.6 | +17.3 | -9.1 | -8.3 | -15.6 | -0.5 | -0.5 | -0.1 | -0.1 |
| offset (0.5, 0, 0) h | -37.9 | -34.3 | -31.9 | -31.9 | +17.7 | -8.8 | -8.1 | -15.3 | -0.2 | -0.2 | -0.1 | -0.1 |
| offset (0, 0.5, 0) h | -35.6 | -34.9 | -42.0 | -42.0 | +16.2 | -9.9 | -9.2 | -16.4 | -1.4 | -1.4 | -0.1 | -0.1 |
| offset (0, 0, 0.5) h | -36.2 | -29.5 | -39.5 | -39.5 | +17.1 | -9.2 | -8.4 | -15.7 | -0.6 | -0.6 | -0.1 | -0.1 |
| offset (0.25, 0.25, 0.25) h | -32.7 | -34.8 | -39.8 | -39.8 | +17.3 | -9.1 | -8.2 | -15.5 | -0.4 | -0.4 | -0.1 | -0.1 |
| offset (0.5, 0.5, 0.5) h | -33.9 | -40.9 | -37.1 | -37.1 | +16.8 | -9.5 | -8.8 | -16.0 | -1.0 | -1.0 | -0.1 | -0.1 |
| offset (0.75, 0.5, 0.25) h | -35.3 | -36.3 | -39.5 | -39.5 | +16.7 | -9.6 | -9.0 | -16.2 | -1.2 | -1.2 | -0.1 | -0.1 |
| offset (0.125, 0.625, 0.375) h | -33.2 | -34.8 | -40.9 | -40.9 | +21.4 | -12.8 | -11.5 | -18.8 | -3.1 | -3.1 | -0.1 | -0.1 |
| X 10° (about the shaft axis) | -33.3 | -30.4 | -40.3 | -40.3 | +18.7 | -8.2 | -9.5 | -16.6 | -2.0 | -2.0 | -0.1 | -0.1 |
| X 22.5° (about the shaft axis) | -32.0 | -34.2 | -41.6 | -41.6 | +9.6 | -9.4 | -11.6 | -18.8 | -6.1 | -6.1 | -0.1 | -0.1 |
| X 45° (about the shaft axis) | -31.5 | -37.2 | -40.2 | -40.2 | +13.3 | -5.6 | -10.8 | -18.0 | -2.6 | -2.6 | -0.1 | -0.1 |
| Z 10° (axis tilted in plane) | -37.5 | -35.4 | -40.6 | -40.6 | +10.7 | -14.5 | -10.4 | -18.6 | -5.5 | -5.5 | -0.1 | -0.1 |
| Z 30° (axis tilted in plane) | -35.1 | -34.5 | -40.0 | -40.0 | +11.1 | -13.9 | -6.6 | -16.5 | +0.8 | +0.8 | -0.1 | -0.1 |
| Y 45° (axis tilted) | -36.9 | -31.1 | -34.9 | -34.9 | +16.3 | -12.4 | -7.4 | -16.0 | -0.2 | -0.2 | -0.1 | -0.1 |
| 37° about (1,2,3) | -36.4 | -32.5 | -36.4 | -36.4 | +11.5 | -13.6 | -9.6 | -17.0 | -2.2 | -2.2 | -0.1 | -0.1 |
| **min** | -37.9 | -40.9 | -42.0 | -42.0 | +9.6 | -14.5 | -11.6 | -18.8 | -6.1 | -6.1 | -0.1 | -0.1 |
| **max** | -31.5 | -29.4 | -31.9 | -31.9 | +21.4 | -5.6 | -6.6 | -15.3 | +0.8 | +0.8 | -0.1 | -0.1 |
| **mean** | -34.8 | -34.0 | -39.0 | -39.0 | +15.5 | -10.4 | -9.2 | -16.7 | -1.7 | -1.7 | -0.1 | -0.1 |
| **std** | +2.0 | +3.1 | +2.7 | +2.7 | +3.4 | +2.5 | +1.4 | +1.2 | +1.9 | +1.9 | +0.0 | +0.0 |
| **range (max−min)** | 6.5 | 11.5 | 10.1 | 10.1 | 11.8 | 9.0 | 5.0 | 3.5 | 6.9 | 6.9 | 0.0 | 0.0 |

#### LC2 tension: −100 MPa pressure on x = 50 (11 309.7 N) — placements at driver h = 0.25 mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)

Peak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices. The app's grid at this h is offset (0, 0, 0).

| placement | global painted | global shellS | global A1u | global A1eq | box cells | box painted | box shell | box shellS | box A1u | box A1eq | covered | at verts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | -29.6 | -28.8 | -39.0 | -39.0 | +13.8 | -4.6 | -11.1 | -17.4 | -1.7 | -1.7 | -0.0 | -0.0 |
| offset (0.5, 0, 0) h | -33.5 | -34.1 | -31.6 | -31.6 | +14.1 | -4.4 | -10.9 | -17.2 | -1.4 | -1.4 | -0.0 | -0.0 |
| offset (0, 0.5, 0) h | -28.6 | -29.3 | -39.1 | -39.1 | +14.1 | -4.3 | -10.9 | -17.2 | -1.4 | -1.4 | -0.0 | -0.0 |
| offset (0, 0, 0.5) h | -28.6 | -28.9 | -38.9 | -38.9 | +14.2 | -4.3 | -10.8 | -17.1 | -1.3 | -1.3 | -0.0 | -0.0 |
| offset (0.25, 0.25, 0.25) h | -31.9 | -34.2 | -37.4 | -37.4 | +13.9 | -4.5 | -11.0 | -17.4 | -1.6 | -1.6 | -0.0 | -0.0 |
| offset (0.5, 0.5, 0.5) h | -32.5 | -37.0 | -33.9 | -33.9 | +18.3 | -7.8 | -9.5 | -15.8 | -0.4 | -0.4 | -0.0 | -0.0 |
| offset (0.75, 0.5, 0.25) h | -33.8 | -34.5 | -37.3 | -37.3 | +18.5 | -7.6 | -9.4 | -15.8 | -0.4 | -0.4 | -0.0 | -0.0 |
| offset (0.125, 0.625, 0.375) h | -31.5 | -33.2 | -39.5 | -39.5 | +22.4 | -11.2 | -11.9 | -18.2 | -2.9 | -2.9 | -0.0 | -0.0 |
| X 10° (about the shaft axis) | -29.9 | -29.2 | -39.4 | -39.4 | +13.3 | -5.0 | -11.5 | -17.8 | -2.1 | -2.1 | -0.0 | -0.0 |
| X 22.5° (about the shaft axis) | -29.9 | -29.3 | -39.4 | -39.4 | +13.3 | -5.0 | -11.4 | -17.7 | -2.0 | -2.0 | -0.0 | -0.0 |
| X 45° (about the shaft axis) | -29.9 | -29.2 | -39.3 | -39.3 | +13.3 | -5.0 | -11.4 | -17.7 | -2.0 | -2.0 | -0.0 | -0.0 |
| Z 10° (axis tilted in plane) | -33.0 | -28.1 | -34.9 | -34.9 | +16.0 | -7.8 | -7.3 | -14.7 | +0.8 | +0.8 | -0.0 | -0.0 |
| Z 30° (axis tilted in plane) | -31.8 | -29.8 | -35.0 | -35.0 | +14.0 | -11.4 | -9.7 | -17.5 | -3.9 | -3.9 | -0.0 | -0.0 |
| Y 45° (axis tilted) | -30.9 | -30.2 | -32.7 | -32.7 | +22.4 | -8.8 | -7.8 | -16.3 | -2.3 | -2.3 | -0.0 | -0.0 |
| 37° about (1,2,3) | -33.1 | -31.5 | -34.7 | -34.7 | +16.4 | -10.3 | -9.8 | -17.2 | -1.5 | -1.5 | -0.0 | -0.0 |
| **min** | -33.8 | -37.0 | -39.5 | -39.5 | +13.3 | -11.4 | -11.9 | -18.2 | -3.9 | -3.9 | -0.0 | -0.0 |
| **max** | -28.6 | -28.1 | -31.6 | -31.6 | +22.4 | -4.3 | -7.3 | -14.7 | +0.8 | +0.8 | -0.0 | -0.0 |
| **mean** | -31.2 | -31.2 | -36.8 | -36.8 | +15.9 | -6.8 | -10.3 | -17.0 | -1.6 | -1.6 | -0.0 | -0.0 |
| **std** | +1.7 | +2.7 | +2.8 | +2.8 | +3.2 | +2.6 | +1.4 | +0.9 | +1.1 | +1.1 | +0.0 | +0.0 |
| **range (max−min)** | 5.2 | 8.8 | 7.9 | 7.9 | 9.2 | 7.1 | 4.6 | 3.4 | 4.7 | 4.7 | 0.0 | 0.0 |

#### LC3 torsion: 5000 N·mm about x on x = 50 — placements at driver h = 0.25 mm (offsets + rotations; box = §27 refine 4, ±8 cells at each placement's painted max)

Peak von Mises error vs the reference (%). `box cells` is what the app's probe card shows. `covered` = the reference maximum over the angles the box's scored patch covers (below 0: the click put the box off the true peak); `at verts` = the reference at the patch's vertices. The app's grid at this h is offset (0, 0, 0).

| placement | global painted | global shellS | global A1u | global A1eq | box cells | box painted | box shell | box shellS | box A1u | box A1eq | covered | at verts |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | -14.1 | -8.5 | -17.7 | -17.7 | +6.2 | -1.5 | -2.1 | -6.2 | +1.0 | +1.0 | -0.0 | -0.0 |
| offset (0.5, 0, 0) h | -18.4 | -15.3 | -14.1 | -14.1 | +6.2 | -1.5 | -2.5 | -6.3 | +1.1 | +1.1 | -0.0 | -0.0 |
| offset (0, 0.5, 0) h | -14.1 | -8.9 | -18.2 | -18.2 | +5.6 | -1.4 | -3.0 | -6.4 | +1.2 | +1.2 | -0.0 | -0.0 |
| offset (0, 0, 0.5) h | -14.0 | -8.9 | -18.2 | -18.2 | +5.6 | -1.4 | -3.1 | -6.4 | +1.2 | +1.2 | -0.0 | -0.0 |
| offset (0.25, 0.25, 0.25) h | -17.2 | -11.1 | -12.6 | -12.6 | +5.9 | -1.5 | -3.2 | -6.4 | +1.0 | +1.0 | -0.0 | -0.0 |
| offset (0.5, 0.5, 0.5) h | -17.4 | -16.1 | -13.6 | -13.6 | +3.5 | -2.1 | -0.3 | -5.4 | +1.0 | +1.0 | -0.0 | -0.0 |
| offset (0.75, 0.5, 0.25) h | -18.0 | -10.2 | -12.5 | -12.5 | +2.9 | -2.7 | -1.1 | -5.7 | +0.7 | +0.7 | -0.0 | -0.0 |
| offset (0.125, 0.625, 0.375) h | -16.0 | -7.8 | -18.1 | -18.1 | +12.5 | -5.0 | -1.3 | -6.4 | -0.5 | -0.5 | -0.0 | -0.0 |
| X 10° (about the shaft axis) | -14.1 | -8.5 | -17.7 | -17.7 | +6.3 | -1.5 | -2.1 | -6.2 | +1.0 | +1.0 | -0.0 | -0.0 |
| X 22.5° (about the shaft axis) | -14.1 | -8.4 | -17.7 | -17.7 | +6.3 | -1.5 | -2.1 | -6.2 | +1.0 | +1.0 | -0.0 | -0.0 |
| X 45° (about the shaft axis) | -14.1 | -8.5 | -17.7 | -17.7 | +6.3 | -1.5 | -2.1 | -6.2 | +1.1 | +1.1 | -0.0 | -0.0 |
| Z 10° (axis tilted in plane) | -17.2 | -9.5 | -13.3 | -13.3 | +9.0 | -4.4 | -2.8 | -5.9 | +0.9 | +0.9 | -0.0 | -0.0 |
| Z 30° (axis tilted in plane) | -17.0 | -10.5 | -14.1 | -14.1 | +4.2 | -4.7 | -3.2 | -6.4 | -1.2 | -1.2 | -0.0 | -0.0 |
| Y 45° (axis tilted) | -16.5 | -12.5 | -13.4 | -13.4 | +6.2 | -4.4 | -1.2 | -6.0 | -0.9 | -0.9 | -0.0 | -0.0 |
| 37° about (1,2,3) | -18.1 | -11.3 | -13.6 | -13.6 | +9.3 | -3.9 | -2.3 | -6.4 | -1.3 | -1.3 | -0.0 | -0.0 |
| **min** | -18.4 | -16.1 | -18.2 | -18.2 | +2.9 | -5.0 | -3.2 | -6.4 | -1.3 | -1.3 | -0.0 | -0.0 |
| **max** | -14.0 | -7.8 | -12.5 | -12.5 | +12.5 | -1.4 | -0.3 | -5.4 | +1.2 | +1.2 | -0.0 | -0.0 |
| **mean** | -16.0 | -10.4 | -15.5 | -15.5 | +6.4 | -2.6 | -2.2 | -6.2 | +0.5 | +0.5 | -0.0 | -0.0 |
| **std** | +1.7 | +2.5 | +2.4 | +2.4 | +2.4 | +1.4 | +0.9 | +0.3 | +0.9 | +0.9 | +0.0 | +0.0 |
| **range (max−min)** | 4.4 | 8.3 | 5.7 | 5.7 | 9.6 | 3.7 | 2.9 | 1.0 | 2.4 | 2.4 | 0.0 | 0.0 |
