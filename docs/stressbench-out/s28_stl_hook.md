
### Deep probe: hook as STL vs STEP

STL 17658 triangles, bounds [0.000, 0.000, 0.000] … [35.000, 70.000, 9.000]; STEP 21838 triangles, bounds [0.000, 0.000, 0.000] … [35.000, 70.000, 9.000]. Reference (Ansys, throat wall) 11.556 MPa.

Working meshes: STL 34971 triangles (14 patches at 10°), STEP 22472 triangles.

| import | h | box h | A1eq first → deepest | err % | box cell max | err % | gate | ρ (cells) | in-box tris | scored | read | A1eq peak ↔ cell max (mm) | read tri ≤ 1.5 cells from the cell max |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| STL | 0.5 | 0.1250 | 11.56 → 11.56 | +0.0 | 13.43 | +16.3 | no | 87.3 | 707 | 396 | 322 | 2.59 | yes |
| STEP | 0.5 | 0.1250 | 11.65 → 11.65 | +0.9 | 13.88 | +20.1 | no | 88.9 | 340 | 148 | 114 | 0.07 | yes |
| STL | 0.25 | 0.0625 | 11.75 → 11.75 | +1.7 | 14.54 | +25.8 | no | 174.8 | 163 | 55 | 55 | 0.34 | yes |
| STEP | 0.25 | 0.0625 | 11.75 → 11.75 | +1.7 | 13.36 | +15.6 | no | 160.7 | 87 | 31 | 31 | 0.96 | yes |
