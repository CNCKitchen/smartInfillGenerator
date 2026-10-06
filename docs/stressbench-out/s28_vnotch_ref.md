
### Tilted mesher at 0° vs the U-notch mesher (levels 0…3)

| LC | U-notch vM | tilted 0° vM | U-notch σ₁ | tilted 0° σ₁ | same to the printed digit |
|---|---|---|---|---|---|
| LC1 | 41.818 | 41.818 | 46.867 | 46.867 | yes |
| LC2 | 616.889 | 616.889 | 691.827 | 691.827 | yes |
| LC3 | 55.219 | 55.219 | 31.881 | 31.881 | yes |

V-notch STEP through meshStep: 19488 triangles, 7 faces, signed volume 15467.44 mm³ against the exact 15486.92 (-0.126 %).

### V-notch reference (axisymmetric Q9 ladder)

| LC | level | elements | von Mises | σ₁ |
|---|---|---|---|---|
| LC1 | 0 | 466 | 25.9087 | 29.0979 |
| LC1 | 1 | 1864 | 25.8888 | 29.0694 |
| LC1 | 2 | 7456 | 25.8886 | 29.0688 |
| LC1 | 3 | 29824 | 25.8865 | 29.0659 |
| LC1 | **Richardson** | | **25.8865** (GCI 0.024 %) | **29.0659** (GCI 0.030 %) |
| LC2 | 0 | 466 | 704.6202 | 791.4412 |
| LC2 | 1 | 1864 | 705.2391 | 792.2489 |
| LC2 | 2 | 7456 | 705.3562 | 792.4841 |
| LC2 | 3 | 29824 | 705.3804 | 792.5534 |
| LC2 | **Richardson** | | **705.3867** (GCI 0.001 %) | **792.5824** (GCI 0.005 %) |
| LC3 | 0 | 466 | 34.3279 | 19.8192 |
| LC3 | 1 | 1864 | 34.3487 | 19.8312 |
| LC3 | 2 | 7456 | 34.3536 | 19.8341 |
| LC3 | 3 | 29824 | 34.3548 | 19.8348 |
| LC3 | **Richardson** | | **34.3552** (GCI 0.001 %) | **19.8350** (GCI 0.001 %) |
