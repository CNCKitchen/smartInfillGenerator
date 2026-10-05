
### Ansys hook study (CNCKTestHook, steel, fixed 1787 / 100 N −Y on 1826, von Mises on the throat wall 1823 + 1752/1822 and their chamfers)

**Ansys (PDF):**

| mesh | size at face (mm) | max vM on face (MPa) | max \|u\| (mm) | min u_y (mm) |
|---|---|---|---|---|
| tet 4 mm (default) | 4 | 10.639 | 0.0074569 | -0.0070854 |
| hex 1 mm | 1 | 11.338 | 0.0075286 | -0.0071504 |
| tet 1.5 mm | 1.5 | 11.388 | 0.0075298 | -0.0071477 |
| tet 1.5 mm + 0.8 mm local | 0.8 | 11.487 | 0.0075226 | -0.0071446 |
| tet 1.5 mm + 0.4 mm local | 0.4 | 11.530 | 0.0075299 | -0.0071488 |

Reference = Richardson through the three tet meshes (1.5 / 0.8 / 0.4 mm at the face): **11.556 MPa** (p = 1.42, ±0.032 MPa = ±0.28 %). Displacement references: the finest Ansys mesh. Working mesh: 22472 triangles, 978 on the scoped faces; wall length 21.27 mm.

#### Ladder (app grid placement)

Peak von Mises over the scoped faces, MPa (signed error vs the Ansys reference, %). |u| / u_y: error of Ansys's two deformation probes (%).

| h (mm) | solid cells | MG it | solve s | max \|u\| % | min u_y % | cells | nearest | painted | mapT | mapF3 | shell | shellS | A1u | A1h |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 13438 | 172 | 1 | -0.58 | -0.54 | 10.72 (-7.2) | 10.72 (-7.2) | 9.59 (-17.0) | 9.56 (-17.3) | 7.03 (-39.2) | 13.03 (+12.8) | 12.15 (+5.1) | 11.11 (-3.9) | 12.15 (+5.1) |
| 0.7 | 39162 | 225 | 2 | -1.46 | -1.25 | 12.38 (+7.1) | 11.45 (-0.9) | 10.57 (-8.5) | 10.54 (-8.8) | 8.26 (-28.6) | 11.51 (-0.4) | 11.50 (-0.5) | 11.21 (-3.0) | 11.50 (-0.5) |
| 0.35 | 307061 | 237 | 18 | +0.48 | +0.55 | 13.33 (+15.4) | 12.67 (+9.6) | 12.01 (+4.0) | 11.74 (+1.6) | 9.42 (-18.5) | 12.44 (+7.7) | 12.18 (+5.4) | 12.25 (+6.0) | 12.25 (+6.0) |

Richardson through h = 1 / 0.7 / 0.35 (limit MPa, observed p, limit error vs Ansys %):

| reader | limit | p | limit err % |
|---|---|---|---|
| cells | 13.535 | 2.49 | +17.13 |
| nearest | 18.043 | 0.29 | +56.14 |
| painted | 15.212 | 0.54 | +31.64 |
| mapT | 13.119 | 0.91 | +13.53 |
| mapF3 | 10.118 | 1.42 | -12.44 |
| shell | non-monotone (13.034 / 11.505 / 12.444) | – | – |
| shellS | non-monotone (12.148 / 11.502 / 12.183) | – | – |
| A1u | non-monotone (11.107 / 11.206 / 12.252) | – | – |
| A1h | non-monotone (12.148 / 11.502 / 12.252) | – | – |

Hot-spot location (s = arc length along the wall from its lower end, z; mm):

| h | cells | nearest | painted | mapT | mapF3 | shell | shellS | A1u | A1h |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.3, 6.5 | 0.2, 6.6 | 11.4, 2.0 | 11.4, 2.0 | 6.5, 1.7 | 0.2, 7.1 | 0.4, 2.5 | 14.0, 3.2 | 0.4, 2.5 |
| 0.7 | 12.0, 2.4 | 12.1, 3.2 | 11.6, 2.8 | 11.6, 2.8 | 10.5, 2.0 | 0.2, 1.9 | 0.4, 2.5 | 12.3, 2.0 | 0.4, 2.5 |
| 0.35 | 10.8, 1.9 | 10.7, 6.2 | 10.7, 6.2 | 10.7, 6.2 | 10.7, 6.2 | 10.8, 5.8 | 10.7, 5.3 | 10.7, 6.2 | 10.7, 6.2 |

![hook h=1](stressbench-img/HA_ladder_h1.png)

![hook h=0.35](stressbench-img/HA_ladder_h0.35.png)

#### Placement at h = 1 mm: grid offsets and rotations

Peak von Mises error vs Ansys (%) per reader; |u| = max-deformation error (%). Offsets shift the grid origin by the given fraction of h relative to the part (bbox-aligned grid); rotations re-voxelize the rotated part with the app's grid rule and rotate the force with it.

_The app's grid at this h coincides with offset (0, 0, 0) (the part's extents are whole multiples of h, Z snaps to the part's bottom), so it is that row._

| placement | solid cells | \|u\| % | cells | nearest | painted | mapT | mapF3 | shell | shellS | A1u | A1h |
|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | 13438 | -0.58 | -7.2 | -7.2 | -17.0 | -17.3 | -39.2 | +12.8 | +5.1 | -3.9 | +5.1 |
| offset (0.5, 0, 0) h | 13625 | -2.48 | -7.9 | -7.9 | -23.5 | -25.5 | -33.6 | +15.8 | +11.6 | +4.4 | +11.6 |
| offset (0, 0.5, 0) h | 13599 | -0.60 | -9.3 | -9.3 | -16.9 | -17.2 | -35.3 | +8.9 | +0.7 | -3.7 | +0.7 |
| offset (0, 0, 0.5) h | 14725 | -1.86 | -7.2 | -7.2 | -14.7 | -15.4 | -38.1 | +5.5 | -0.8 | -1.6 | -0.8 |
| offset (0.25, 0.25, 0.25) h | 14907 | -1.19 | -15.2 | -15.2 | -19.5 | -19.9 | -16.5 | +5.3 | +0.4 | -0.5 | +0.4 |
| offset (0.5, 0.5, 0.5) h | 14993 | -4.11 | -14.3 | -14.3 | -23.7 | -24.6 | -30.6 | +12.9 | +8.7 | +4.9 | +8.7 |
| offset (0.75, 0.5, 0.25) h | 14997 | -3.05 | +2.7 | +2.7 | -8.1 | -10.0 | -34.9 | -0.2 | -3.4 | -1.7 | -2.4 |
| offset (0.125, 0.625, 0.375) h | 14828 | -2.32 | -8.8 | -8.8 | -15.4 | -16.5 | -27.7 | -0.1 | -1.6 | -1.4 | -1.6 |
| Z 10 deg (in plane) | 13693 | -3.52 | -0.4 | -0.4 | -12.8 | -13.5 | -38.3 | +0.5 | -4.8 | -1.9 | -4.8 |
| Z 22.5 deg (in plane) | 13672 | +0.93 | -11.4 | -11.4 | -17.8 | -19.5 | -30.5 | +18.1 | +7.7 | +6.8 | +7.7 |
| Z 45 deg (in plane) | 13632 | +0.65 | -6.9 | -6.9 | -13.6 | -13.7 | -20.2 | +14.0 | +10.2 | +1.4 | +10.2 |
| X 90 deg (stood on edge) | 14723 | -1.73 | -6.4 | -6.4 | -14.0 | -14.6 | -37.4 | +6.4 | +0.1 | -0.7 | +0.1 |
| X 30 deg (tilted) | 14300 | +0.04 | -4.8 | -4.8 | -14.9 | -15.8 | -37.4 | +2.9 | -5.3 | -0.7 | -3.3 |
| Y 45 deg (tilted) | 13862 | +0.59 | -5.9 | -6.2 | -15.8 | -17.5 | -22.7 | +5.1 | +2.8 | +3.1 | +2.8 |
| 37 deg about (1,2,3) | 14413 | +0.74 | +1.9 | +1.9 | -11.8 | -12.4 | -21.5 | +13.6 | +2.9 | +2.5 | +2.9 |
| **min** | | -4.11 | -15.2 | -15.2 | -23.7 | -25.5 | -39.2 | -0.2 | -5.3 | -3.9 | -4.8 |
| **max** | | +0.93 | +2.7 | +2.7 | -8.1 | -10.0 | -16.5 | +18.1 | +11.6 | +6.8 | +11.6 |
| **mean** | | -1.23 | -6.7 | -6.8 | -16.0 | -16.9 | -30.9 | +8.1 | +2.3 | +0.5 | +2.5 |
| **std** | | +1.65 | +5.2 | +5.2 | +4.1 | +4.2 | +7.5 | +6.1 | +5.4 | +3.2 | +5.1 |
| **range (max−min)** | | 5.05 | 17.9 | 17.9 | 15.6 | 15.5 | 22.7 | 18.4 | 16.9 | 10.7 | 16.4 |

#### Placement at h = 0.7 mm: grid offsets and rotations

Peak von Mises error vs Ansys (%) per reader; |u| = max-deformation error (%). Offsets shift the grid origin by the given fraction of h relative to the part (bbox-aligned grid); rotations re-voxelize the rotated part with the app's grid rule and rotate the force with it.

_The app's grid at this h coincides with offset (0, 0, 0) (the part's extents are whole multiples of h, Z snaps to the part's bottom), so it is that row._

| placement | solid cells | \|u\| % | cells | nearest | painted | mapT | mapF3 | shell | shellS | A1u | A1h |
|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | 39162 | -1.46 | +7.1 | -0.9 | -8.5 | -8.8 | -28.6 | -0.4 | -0.5 | -3.0 | -0.5 |
| offset (0.5, 0, 0) h | 39597 | -1.35 | -7.4 | -7.4 | -10.9 | -11.5 | -28.4 | +0.3 | -2.2 | +0.1 | +0.0 |
| offset (0, 0.5, 0) h | 39368 | -1.82 | +7.9 | +0.3 | -9.6 | -10.7 | -28.8 | +1.9 | -4.1 | -3.0 | -4.8 |
| offset (0, 0, 0.5) h | 41372 | -0.91 | +2.6 | +2.6 | -9.1 | -9.4 | -29.2 | +3.5 | +2.8 | -3.5 | +2.8 |
| offset (0.25, 0.25, 0.25) h | 39520 | +1.81 | +10.0 | +10.0 | -3.6 | -6.9 | -25.7 | +7.1 | +3.9 | +2.1 | +3.9 |
| offset (0.5, 0.5, 0.5) h | 42089 | +1.00 | -4.0 | -4.2 | -8.8 | -9.1 | -27.9 | -0.3 | -2.0 | +1.1 | -0.2 |
| offset (0.75, 0.5, 0.25) h | 39778 | +1.74 | -9.3 | -9.3 | -13.2 | -13.5 | -10.3 | +13.4 | +5.0 | +4.1 | +4.1 |
| offset (0.125, 0.625, 0.375) h | 41600 | -0.83 | +3.8 | +3.8 | -6.9 | -7.8 | -30.7 | -1.0 | -4.6 | -2.7 | -2.8 |
| Z 10 deg (in plane) | 39538 | +1.04 | -9.4 | -11.7 | -13.4 | -13.6 | -13.4 | +7.2 | +4.0 | +5.3 | +5.3 |
| Z 22.5 deg (in plane) | 39484 | -1.83 | -2.2 | -8.5 | -13.2 | -14.5 | -18.8 | +5.8 | -0.1 | +0.5 | -0.5 |
| Z 45 deg (in plane) | 39296 | +0.44 | -1.3 | -1.3 | -8.0 | -8.1 | -14.5 | +16.8 | +6.2 | +2.4 | +3.0 |
| X 90 deg (stood on edge) | 39291 | -1.66 | +6.1 | -1.1 | -9.1 | -9.4 | -29.7 | -0.7 | -1.3 | -4.4 | -1.3 |
| X 30 deg (tilted) | 40345 | -1.07 | +5.3 | +5.3 | -8.6 | -9.5 | -29.1 | +0.2 | -3.3 | -3.1 | -3.1 |
| Y 45 deg (tilted) | 38752 | +1.23 | +1.0 | +0.9 | -10.1 | -11.8 | -11.6 | +13.1 | +9.1 | +6.8 | +8.4 |
| 37 deg about (1,2,3) | 40550 | -0.36 | +3.8 | +3.8 | -9.8 | -10.4 | -16.0 | +6.7 | +2.5 | +1.5 | +2.5 |
| **min** | | -1.83 | -9.4 | -11.7 | -13.4 | -14.5 | -30.7 | -1.0 | -4.6 | -4.4 | -4.8 |
| **max** | | +1.81 | +10.0 | +10.0 | -3.6 | -6.9 | -10.3 | +16.8 | +9.1 | +6.8 | +8.4 |
| **mean** | | -0.27 | +0.9 | -1.2 | -9.5 | -10.3 | -22.9 | +4.9 | +1.0 | +0.3 | +1.1 |
| **std** | | +1.34 | +6.3 | +6.1 | +2.6 | +2.2 | +7.7 | +5.8 | +4.1 | +3.5 | +3.6 |
| **range (max−min)** | | 3.64 | 19.4 | 21.7 | 9.8 | 7.5 | 20.4 | 17.8 | 13.7 | 11.2 | 13.2 |

#### Placement at h = 0.35 mm: grid offsets and rotations

Peak von Mises error vs Ansys (%) per reader; |u| = max-deformation error (%). Offsets shift the grid origin by the given fraction of h relative to the part (bbox-aligned grid); rotations re-voxelize the rotated part with the app's grid rule and rotate the force with it.

_The app's grid at this h coincides with offset (0, 0, 0) (the part's extents are whole multiples of h, Z snaps to the part's bottom), so it is that row._

| placement | solid cells | \|u\| % | cells | nearest | painted | mapT | mapF3 | shell | shellS | A1u | A1h |
|---|---|---|---|---|---|---|---|---|---|---|---|
| offset (0, 0, 0) h | 307061 | +0.48 | +15.4 | +9.6 | +4.0 | +1.6 | -18.5 | +7.7 | +5.4 | +6.0 | +6.0 |
| offset (0.5, 0, 0) h | 308073 | +1.03 | +1.0 | -3.3 | -5.0 | -5.2 | -4.9 | +6.0 | +1.9 | +2.9 | +2.9 |
| offset (0, 0.5, 0) h | 307381 | +0.25 | +15.4 | +15.4 | +3.3 | +2.0 | -18.2 | +8.0 | +4.1 | +4.9 | +4.9 |
| offset (0, 0, 0.5) h | 316580 | +0.16 | +12.5 | +10.8 | +3.9 | +1.6 | -18.0 | +7.6 | +5.2 | +6.1 | +6.1 |
| offset (0.25, 0.25, 0.25) h | 308964 | -0.37 | -0.7 | -0.7 | -5.3 | -5.4 | -15.6 | +2.2 | -1.3 | +0.3 | +0.3 |
| offset (0.5, 0.5, 0.5) h | 317940 | +0.59 | +2.5 | -6.5 | -5.9 | -6.1 | -5.5 | +7.8 | +2.3 | +1.8 | +1.8 |
| offset (0.75, 0.5, 0.25) h | 309501 | +0.50 | +15.0 | +6.8 | -3.8 | -4.4 | -15.3 | +2.2 | +1.2 | -0.1 | +1.2 |
| offset (0.125, 0.625, 0.375) h | 308020 | -0.03 | +1.5 | -1.1 | -6.2 | -6.3 | -16.4 | +2.2 | -1.5 | -0.7 | -0.7 |
| Z 10 deg (in plane) | 308526 | +0.76 | +9.2 | +8.8 | -0.0 | -0.8 | -16.7 | +5.9 | -0.2 | +1.9 | -0.6 |
| Z 22.5 deg (in plane) | 308406 | +0.07 | +6.3 | -3.2 | -7.2 | -8.9 | -15.2 | +4.7 | +1.9 | +2.9 | +1.6 |
| Z 45 deg (in plane) | 308578 | -0.08 | -0.3 | -0.8 | -3.6 | -3.6 | -4.9 | +10.1 | +4.0 | +5.0 | +5.0 |
| X 90 deg (stood on edge) | 307520 | -0.11 | +10.6 | +8.6 | +3.1 | +0.8 | -19.1 | +6.9 | +4.6 | +5.2 | +5.2 |
| X 30 deg (tilted) | 310494 | +0.33 | +16.1 | +11.4 | +4.5 | +3.3 | -18.3 | +6.9 | +5.1 | +5.9 | +5.9 |
| Y 45 deg (tilted) | 309002 | +0.79 | +4.4 | +4.4 | -3.6 | -3.9 | -6.5 | -1.5 | -1.9 | +0.7 | -0.9 |
| 37 deg about (1,2,3) | 311253 | +0.62 | +0.7 | -0.8 | -6.4 | -6.9 | -6.3 | +3.7 | +1.1 | +2.4 | +0.6 |
| **min** | | -0.37 | -0.7 | -6.5 | -7.2 | -8.9 | -19.1 | -1.5 | -1.9 | -0.7 | -0.9 |
| **max** | | +1.03 | +16.1 | +15.4 | +4.5 | +3.3 | -4.9 | +10.1 | +5.4 | +6.1 | +6.1 |
| **mean** | | +0.33 | +7.3 | +4.0 | -1.9 | -2.8 | -13.3 | +5.3 | +2.1 | +3.0 | +2.6 |
| **std** | | +0.39 | +6.4 | +6.7 | +4.5 | +3.9 | +5.8 | +3.1 | +2.6 | +2.4 | +2.7 |
| **range (max−min)** | | 1.40 | 16.8 | 21.9 | 11.7 | 12.2 | 14.3 | 11.6 | 7.3 | 6.8 | 7.0 |
