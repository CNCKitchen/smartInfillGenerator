
## §28.3 validation — the deep probe through the production entry point

Error % vs each family's reference. Pass rule (pre-registered): −5 … +6 % on every run. `peak on feature` = the headline corner lies on the family's scored feature faces (the reference's surface).

### Shaft fillets (§10.6 cases, σ₁ vs the axisymmetric reference)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| T7real LC1 hc 0.5 | +5.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 166 k tris) | yes | 0.57 M | 14.3 | nested |
| T7real LC1 hc 0.25 | +1.9 | — | 16.0 | re-tess (2 faces, 133 k tris) | yes | 0.31 M | 7.8 | one box |
| T7real LC2 hc 0.5 | -0.8 | fired | 8.0 → 32.0 | re-tess (3 faces, 166 k tris) | yes | 0.57 M | 11.2 | nested |
| T7real LC2 hc 0.25 | +2.8 | — | 16.0 | re-tess (2 faces, 133 k tris) | yes | 0.31 M | 7.5 | one box |
| T7real LC3 hc 0.5 | +0.6 | fired | 8.0 → 32.0 | re-tess (3 faces, 166 k tris) | yes | 0.57 M | 15.0 | nested |
| T7real LC3 hc 0.25 | +4.2 | — | 16.0 | re-tess (2 faces, 133 k tris) | yes | 0.31 M | 7.7 | one box |
| T7syn LC1 hc 0.5 | +1.8 | fired | 8.0 → 32.0 | imported | yes | 0.57 M | 15.4 | nested |
| T7syn LC1 hc 0.25 | +2.7 | — | 16.0 | imported | yes | 0.31 M | 11.1 | one box |
| T7syn LC2 hc 0.5 | -0.8 | fired | 8.0 → 32.0 | imported | yes | 0.57 M | 13.7 | nested |
| T7syn LC2 hc 0.25 | +3.4 | — | 16.0 | imported | yes | 0.31 M | 11.4 | one box |
| T7syn LC3 hc 0.5 | +1.0 | fired | 8.0 → 32.0 | imported | yes | 0.57 M | 14.8 | nested |
| T7syn LC3 hc 0.25 | +4.6 | — | 16.0 | imported | yes | 0.31 M | 11.1 | one box |
| T8r0.5 tension hc 0.4 | +1.3 | fired | 5.0 → 20.0 | re-tess (3 faces, 144 k tris) | yes | 0.59 M | 9.5 | nested |
| T8r0.5 bending hc 0.4 | +0.6 | fired | 5.0 → 20.0 | re-tess (3 faces, 144 k tris) | yes | 0.63 M | 7.9 | nested |
| T8r1 tension hc 0.4 | +2.7 | — | 10.0 | re-tess (3 faces, 155 k tris) | yes | 0.28 M | 13.4 | one box |
| T8r1 bending hc 0.4 | +2.8 | — | 10.0 | re-tess (3 faces, 154 k tris) | yes | 0.31 M | 12.7 | one box |
| T8r2 tension hc 0.4 | +3.2 | — | 20.0 | re-tess (3 faces, 115 k tris) | yes | 0.28 M | 8.8 | one box |
| T8r2 bending hc 0.4 | +3.9 | — | 20.0 | re-tess (3 faces, 115 k tris) | yes | 0.31 M | 7.2 | one box |

### hook — reference: Ansys extrapolated 11.556 MPa (von Mises)

#### hook — driver h = 0.5 mm

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +0.0 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.24 M | 3.4 | one box |
| offx50 | -0.1 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.26 M | 2.5 | one box |
| offy50 | -0.1 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.26 M | 2.9 | one box |
| offz50 | -0.5 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.24 M | 2.2 | one box |
| off252525 | -0.4 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.26 M | 3.0 | one box |
| off505050 | -0.7 | — | 88.8 | re-tess (5 faces, 22 k tris) | yes | 0.30 M | 3.9 | one box |
| off755025 | +0.3 | — | 88.9 | re-tess (4 faces, 22 k tris) | yes | 0.24 M | 2.4 | one box |
| off126337 | +0.6 | — | 86.0 | re-tess (5 faces, 22 k tris) | yes | 0.28 M | 3.0 | one box |
| rz10 | +0.7 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.24 M | 2.5 | one box |
| rz22 | +0.7 | — | 88.9 | re-tess (5 faces, 22 k tris) | yes | 0.31 M | 2.5 | one box |
| rz45 | +4.8 | — | 86.0 | re-tess (4 faces, 22 k tris) | yes | 0.31 M | 4.0 | one box |
| rx90 | +0.1 | — | 88.8 | re-tess (4 faces, 22 k tris) | yes | 0.31 M | 2.1 | one box |
| rx30 | +0.9 | — | 88.8 | re-tess (5 faces, 22 k tris) | yes | 0.31 M | 2.9 | one box |
| ry45 | +1.9 | — | 86.2 | re-tess (5 faces, 22 k tris) | yes | 0.31 M | 3.0 | one box |
| robl | +1.1 | — | 88.4 | re-tess (4 faces, 22 k tris) | yes | 0.31 M | 3.5 | one box |

#### hook — driver h = 0.25 mm

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +0.9 | — | 177.9 | re-tess (2 faces, 22 k tris) | yes | 0.31 M | 2.4 | one box |
| offx50 | +1.3 | — | 171.9 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 2.7 | one box |
| offy50 | +0.9 | — | 177.9 | re-tess (2 faces, 22 k tris) | yes | 0.31 M | 1.5 | one box |
| offz50 | +0.7 | — | 177.9 | re-tess (2 faces, 22 k tris) | yes | 0.31 M | 1.5 | one box |
| off252525 | +1.1 | — | 177.9 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 1.7 | one box |
| off505050 | +1.2 | — | 177.9 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 1.6 | one box |
| off755025 | +2.6 | — | 142.2 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 1.7 | one box |
| off126337 | +1.6 | — | 177.8 | re-tess (2 faces, 22 k tris) | yes | 0.31 M | 2.2 | one box |
| rz10 | +2.2 | — | 174.1 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 1.7 | one box |
| rz22 | +1.0 | — | 143.7 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 2.4 | one box |
| rz45 | +2.1 | — | 174.0 | re-tess (4 faces, 22 k tris) | yes | 0.31 M | 1.9 | one box |
| rx90 | +0.9 | — | 177.9 | re-tess (2 faces, 22 k tris) | yes | 0.31 M | 1.5 | one box |
| rx30 | +1.2 | — | 177.5 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 2.6 | one box |
| ry45 | +2.0 | — | 177.6 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 1.9 | one box |
| robl | +0.8 | — | 177.5 | re-tess (3 faces, 22 k tris) | yes | 0.31 M | 1.5 | one box |

### T12 — exact pure oblique bending (σ₁)

#### T12 sharp LC-A, driver h = 0.5 (σ_max 10.000)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +1.8 | — | ∞ | imported | yes | 0.12 M | 3.3 | one box |
| offx50 | +1.8 | — | ∞ | imported | yes | 0.12 M | 3.4 | one box |
| offy50 | -1.7 | — | ∞ | imported | yes | 0.12 M | 3.3 | one box |
| offz50 | +0.2 | — | ∞ | imported | yes | 0.12 M | 3.3 | one box |
| off126337 | +4.0 | — | ∞ | imported | yes | 0.16 M | 3.2 | one box |
| roll15 | +0.3 | — | 2266652.1 | imported | yes | 0.22 M | 6.1 | one box |
| roll30 | +1.0 | — | 12380844.2 | imported | yes | 0.20 M | 5.6 | one box |
| yaw10 | +5.5 | — | 109889.5 | imported | yes | 0.18 M | 4.2 | one box |
| obl37 | +4.3 | — | 411087.8 | imported | yes | 0.31 M | 7.8 | one box |

#### T12 sharp LC-A, driver h = 0.25 (σ_max 10.000)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | -0.1 | — | ∞ | imported | yes | 0.30 M | 1.5 | one box |
| offx50 | -0.1 | — | ∞ | imported | yes | 0.30 M | 1.5 | one box |
| offy50 | -1.5 | — | ∞ | imported | yes | 0.16 M | 1.4 | one box |
| offz50 | +0.1 | — | ∞ | imported | yes | 0.21 M | 1.6 | one box |
| off126337 | +5.0 | — | ∞ | imported | yes | 0.28 M | 1.8 | one box |
| roll15 | -0.2 | — | 22945887.6 | imported | yes | 0.24 M | 1.8 | one box |
| roll30 | +0.3 | — | 26960562.8 | imported | yes | 0.31 M | 1.8 | one box |
| yaw10 | +5.0 | — | 5594465.8 | imported | yes | 0.20 M | 1.8 | one box |
| obl37 | +1.7 | — | 54025.6 | imported | yes | 0.31 M | 2.6 | one box |

#### T12 sharp LC-C, driver h = 0.5 (σ_max 12.500)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +1.1 | — | ∞ | imported | yes | 0.12 M | 3.2 | one box |
| offx50 | +1.1 | — | ∞ | imported | yes | 0.12 M | 3.5 | one box |
| offy50 | -1.7 | — | ∞ | imported | yes | 0.12 M | 3.6 | one box |
| offz50 | -2.6 | — | ∞ | imported | yes | 0.16 M | 3.3 | one box |
| off126337 | +3.3 | — | ∞ | imported | yes | 0.16 M | 3.2 | one box |
| roll15 | -0.3 | — | 2266652.1 | imported | yes | 0.23 M | 5.5 | one box |
| roll30 | +0.4 | — | 12380844.2 | imported | yes | 0.20 M | 6.6 | one box |
| yaw10 | +3.8 | — | 4989488.0 | imported | yes | 0.17 M | 4.2 | one box |
| obl37 | +4.4 | — | 6339239.4 | imported | yes | 0.31 M | 6.0 | one box |

#### T12 sharp LC-C, driver h = 0.25 (σ_max 12.500)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | -0.4 | — | ∞ | imported | yes | 0.16 M | 1.3 | one box |
| offx50 | -0.4 | — | ∞ | imported | yes | 0.16 M | 1.3 | one box |
| offy50 | -1.6 | — | ∞ | imported | yes | 0.16 M | 1.4 | one box |
| offz50 | -2.0 | — | ∞ | imported | yes | 0.28 M | 1.7 | one box |
| off126337 | +4.4 | — | ∞ | imported | yes | 0.28 M | 1.7 | one box |
| roll15 | -0.4 | — | 64844651.8 | imported | yes | 0.31 M | 2.1 | one box |
| roll30 | -0.0 | — | 26960562.8 | imported | yes | 0.30 M | 2.9 | one box |
| yaw10 | +0.3 | — | 5815249.1 | imported | yes | 0.17 M | 1.5 | one box |
| obl37 | +0.7 | — | 19389888.8 | imported | yes | 0.31 M | 2.5 | one box |

#### T12 chamfer30 LC-A, driver h = 0.5 (σ_max 10.000)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +1.3 | — | 43595158.0 | imported | yes | 0.14 M | 1.8 | one box |
| offx50 | +1.3 | — | 43595158.0 | imported | yes | 0.14 M | 1.8 | one box |
| offy50 | -0.7 | — | ∞ | imported | yes | 0.14 M | 1.8 | one box |
| offz50 | +0.7 | — | ∞ | imported | yes | 0.16 M | 2.1 | one box |
| off126337 | +0.9 | — | ∞ | imported | yes | 0.21 M | 3.1 | one box |
| roll15 | +1.1 | — | ∞ | imported | yes | 0.16 M | 2.4 | one box |
| roll30 | +1.0 | — | 77324579.4 | imported | yes | 0.24 M | 2.1 | one box |
| yaw10 | +4.9 | — | 2616016.8 | imported | yes | 0.22 M | 1.7 | one box |
| obl37 | +3.4 | — | 2589558.9 | imported | yes | 0.31 M | 2.1 | one box |

#### T12 chamfer30 LC-A, driver h = 0.25 (σ_max 10.000)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +0.0 | — | 87190315.5 | imported | yes | 0.24 M | 0.8 | one box |
| offx50 | +0.0 | — | 87190315.5 | imported | yes | 0.24 M | 0.9 | one box |
| offy50 | -0.8 | — | ∞ | imported | yes | 0.30 M | 1.0 | one box |
| offz50 | -0.0 | — | 87190315.5 | imported | yes | 0.26 M | 0.8 | one box |
| off126337 | +0.8 | — | ∞ | imported | yes | 0.30 M | 1.1 | one box |
| roll15 | +0.5 | — | 89890751.6 | imported | yes | 0.30 M | 1.1 | one box |
| roll30 | +0.6 | — | 71241917.5 | imported | yes | 0.31 M | 1.1 | one box |
| yaw10 | +3.8 | — | 9963984.9 | imported | yes | 0.31 M | 1.4 | one box |
| obl37 | +1.2 | — | 6745186.7 | imported | yes | 0.31 M | 2.4 | one box |

#### T12 chamfer30 LC-C, driver h = 0.5 (σ_max 11.250)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | +0.9 | — | 43595158.0 | imported | yes | 0.14 M | 1.8 | one box |
| offx50 | +0.9 | — | 43595158.0 | imported | yes | 0.14 M | 1.9 | one box |
| offy50 | -0.7 | — | ∞ | imported | yes | 0.14 M | 2.5 | one box |
| offz50 | -1.3 | — | 43595158.0 | imported | yes | 0.20 M | 2.3 | one box |
| off126337 | +0.5 | — | 43595158.0 | imported | yes | 0.20 M | 2.6 | one box |
| roll15 | +0.6 | — | ∞ | imported | yes | 0.16 M | 2.5 | one box |
| roll30 | +0.6 | — | 87190300.0 | imported | yes | 0.26 M | 5.7 | one box |
| yaw10 | +3.4 | — | 12259946.4 | imported | yes | 0.20 M | 2.0 | one box |
| obl37 | +2.8 | — | 10883535.2 | imported | yes | 0.31 M | 2.9 | one box |

#### T12 chamfer30 LC-C, driver h = 0.25 (σ_max 11.250)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| off000 | -0.1 | — | ∞ | imported | yes | 0.24 M | 1.3 | one box |
| offx50 | -0.1 | — | 87190315.5 | imported | yes | 0.24 M | 0.9 | one box |
| offy50 | -0.9 | — | ∞ | imported | yes | 0.24 M | 1.0 | one box |
| offz50 | -1.1 | — | ∞ | imported | yes | 0.30 M | 0.9 | one box |
| off126337 | +0.1 | — | 87190315.5 | imported | yes | 0.30 M | 1.5 | one box |
| roll15 | +0.3 | — | ∞ | imported | yes | 0.26 M | 1.0 | one box |
| roll30 | +0.3 | — | 154649158.2 | imported | yes | 0.31 M | 1.3 | one box |
| yaw10 | +0.5 | — | 43654747.6 | imported | yes | 0.26 M | 1.1 | one box |
| obl37 | +1.2 | — | 7630324.1 | imported | yes | 0.31 M | 2.1 | one box |

### groove — reference (axisymmetric Q9 ladder, levels 0…3)

| LC | von Mises | GCI % | σ₁ | GCI % |
|---|---|---|---|---|
| LC1 | 41.866 | 0.021 | 46.054 | 0.028 |
| LC2 | 288.958 | 0.025 | 317.932 | 0.025 |
| LC3 | 55.993 | 0.001 | 32.327 | 0.001 |

#### groove — driver h = 0.5 mm (von Mises vs the reference)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| LC1 off000 | -0.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 10.0 | nested |
| LC2 off000 | +3.0 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.48 M | 7.5 | nested |
| LC3 off000 | +2.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 8.8 | nested |
| LC1 offx50 | +0.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 8.6 | nested |
| LC2 offx50 | +2.8 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 6.3 | nested |
| LC3 offx50 | +2.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 8.0 | nested |
| LC1 offy50 | -1.9 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 9.8 | nested |
| LC2 offy50 | -0.2 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 8.1 | nested |
| LC3 offy50 | +1.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.49 M | 11.3 | nested |
| LC1 offz50 | -0.9 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 8.0 | nested |
| LC2 offz50 | +3.1 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 5.8 | nested |
| LC3 offz50 | +1.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.49 M | 7.0 | nested |
| LC1 off252525 | -0.6 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 7.4 | nested |
| LC2 off252525 | +0.8 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.55 M | 8.4 | nested |
| LC3 off252525 | -0.6 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 11.5 | nested |
| LC1 off505050 | +0.1 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 6.9 | nested |
| LC2 off505050 | -1.1 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.61 M | 5.6 | nested |
| LC3 off505050 | +1.8 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.61 M | 11.7 | nested |
| LC1 off755025 | -1.0 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 9.6 | nested |
| LC2 off755025 | -0.7 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 7.8 | nested |
| LC3 off755025 | +1.0 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 10.7 | nested |
| LC1 off126337 | -3.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 5.1 | nested |
| LC2 off126337 | +0.8 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.55 M | 9.0 | nested |
| LC3 off126337 | +0.6 | fired | 4.0 → 16.0 | re-tess (3 faces, 403 k tris) | yes | 0.63 M | 7.9 | nested |
| LC1 rx10 | -1.6 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 5.6 | nested |
| LC2 rx10 | +0.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 14.7 | nested |
| LC3 rx10 | +2.2 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 7.4 | nested |
| LC1 rx22 | -2.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 6.2 | nested |
| LC2 rx22 | +0.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 403 k tris) | yes | 0.50 M | 15.5 | nested |
| LC3 rx22 | +2.4 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 6.7 | nested |
| LC1 rx45 | -0.9 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 5.7 | nested |
| LC2 rx45 | +0.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.48 M | 18.2 | nested |
| LC3 rx45 | +2.5 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 7.5 | nested |
| LC1 rz10 | +0.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 5.8 | nested |
| LC2 rz10 | -0.1 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.57 M | 11.9 | nested |
| LC3 rz10 | +0.2 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.57 M | 8.1 | nested |
| LC1 rz30 | -0.8 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.61 M | 16.0 | nested |
| LC2 rz30 | +0.2 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.61 M | 8.3 | nested |
| LC3 rz30 | -1.5 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.61 M | 21.3 | nested |
| LC1 ry45 | -2.1 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.50 M | 7.6 | nested |
| LC2 ry45 | +0.9 | fired | 4.0 → 16.0 | re-tess (3 faces, 403 k tris) | yes | 0.57 M | 14.1 | nested |
| LC3 ry45 | -1.9 | fired | 4.0 → 16.0 | re-tess (3 faces, 403 k tris) | yes | 0.57 M | 7.2 | nested |
| LC1 robl | -1.6 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 10.7 | nested |
| LC2 robl | +0.3 | fired | 4.0 → 16.0 | re-tess (3 faces, 400 k tris) | yes | 0.63 M | 16.3 | nested |
| LC3 robl | -1.5 | fired | 4.0 → 16.0 | re-tess (3 faces, 403 k tris) | yes | 0.63 M | 11.7 | nested |

#### groove — driver h = 0.25 mm (von Mises vs the reference)

| run | error % | gate | ρ (box cells, first → nested) | surface | peak on feature | cells | s | levels |
|---|---|---|---|---|---|---|---|---|
| LC1 off000 | +0.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 25.5 | nested |
| LC2 off000 | -0.7 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 25.7 | nested |
| LC3 off000 | +0.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 33.1 | nested |
| LC1 offx50 | +0.5 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 21.9 | nested |
| LC2 offx50 | -0.6 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 13.8 | nested |
| LC3 offx50 | +0.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 17.4 | nested |
| LC1 offy50 | -0.7 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 17.6 | nested |
| LC2 offy50 | +1.4 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 16.9 | nested |
| LC3 offy50 | -0.5 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 25.6 | nested |
| LC1 offz50 | +0.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 21.5 | nested |
| LC2 offz50 | +1.5 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 25.9 | nested |
| LC3 offz50 | -0.6 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 25.3 | nested |
| LC1 off252525 | +0.4 | fired | 8.0 → 32.0 | re-tess (3 faces, 874 k tris) | yes | 0.63 M | 25.8 | nested |
| LC2 off252525 | +1.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 17.8 | nested |
| LC3 off252525 | -0.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 31.1 | nested |
| LC1 off505050 | -0.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 21.0 | nested |
| LC2 off505050 | -0.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 874 k tris) | yes | 0.63 M | 12.2 | nested |
| LC3 off505050 | +0.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 18.4 | nested |
| LC1 off755025 | -0.4 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 20.2 | nested |
| LC2 off755025 | -0.9 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 13.4 | nested |
| LC3 off755025 | -0.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 20.2 | nested |
| LC1 off126337 | -1.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 13.5 | nested |
| LC2 off126337 | +0.9 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 16.8 | nested |
| LC3 off126337 | -0.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 29.8 | nested |
| LC1 rx10 | -1.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 15.4 | nested |
| LC2 rx10 | -1.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 15.6 | nested |
| LC3 rx10 | +0.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 20.8 | nested |
| LC1 rx22 | -1.8 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 28.5 | nested |
| LC2 rx22 | -1.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 16.0 | nested |
| LC3 rx22 | +0.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 24.6 | nested |
| LC1 rx45 | -0.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 17.9 | nested |
| LC2 rx45 | -1.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 25.5 | nested |
| LC3 rx45 | +0.1 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.57 M | 21.0 | nested |
| LC1 rz10 | +0.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 13.2 | nested |
| LC2 rz10 | +1.5 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 24.3 | nested |
| LC3 rz10 | +0.9 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 30.9 | nested |
| LC1 rz30 | -0.5 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 27.4 | nested |
| LC2 rz30 | -1.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 29.0 | nested |
| LC3 rz30 | -0.6 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 23.4 | nested |
| LC1 ry45 | +0.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.52 M | 14.7 | nested |
| LC2 ry45 | -0.6 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 13.4 | nested |
| LC3 ry45 | +0.0 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 18.4 | nested |
| LC1 robl | -1.2 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 12.8 | nested |
| LC2 robl | -0.3 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 17.3 | nested |
| LC3 robl | +0.7 | fired | 8.0 → 32.0 | re-tess (3 faces, 873 k tris) | yes | 0.63 M | 16.4 | nested |

### Verdict by the pre-registered rule

| group | runs | worst under | worst over | pass (−5 … +6) | gate fired | peak off the feature |
|---|---|---|---|---|---|---|
| T12 chamfer30 LC-A h0.25 | 9 | -0.8 | +3.8 | **pass** | 0 | 0 |
| T12 chamfer30 LC-A h0.5 | 9 | -0.7 | +4.9 | **pass** | 0 | 0 |
| T12 chamfer30 LC-C h0.25 | 9 | -1.1 | +1.2 | **pass** | 0 | 0 |
| T12 chamfer30 LC-C h0.5 | 9 | -1.3 | +3.4 | **pass** | 0 | 0 |
| T12 sharp LC-A h0.25 | 9 | -1.5 | +5.0 | **pass** | 0 | 0 |
| T12 sharp LC-A h0.5 | 9 | -1.7 | +5.5 | **pass** | 0 | 0 |
| T12 sharp LC-C h0.25 | 9 | -2.0 | +4.4 | **pass** | 0 | 0 |
| T12 sharp LC-C h0.5 | 9 | -2.6 | +4.4 | **pass** | 0 | 0 |
| groove LC1 h0.25 | 15 | -1.8 | +0.5 | **pass** | 15 | 0 |
| groove LC1 h0.5 | 15 | -3.3 | +0.4 | **pass** | 15 | 0 |
| groove LC2 h0.25 | 15 | -1.2 | +1.5 | **pass** | 15 | 0 |
| groove LC2 h0.5 | 15 | -1.1 | +3.1 | **pass** | 15 | 0 |
| groove LC3 h0.25 | 15 | -0.6 | +0.9 | **pass** | 15 | 0 |
| groove LC3 h0.5 | 15 | -1.9 | +2.5 | **pass** | 15 | 0 |
| hook h0.25 | 15 | +0.7 | +2.6 | **pass** | 0 | 0 |
| hook h0.5 | 15 | -0.7 | +4.8 | **pass** | 0 | 0 |
| shafts T7real | 6 | -0.8 | +5.0 | **pass** | 3 | 0 |
| shafts T7syn | 6 | -0.8 | +4.6 | **pass** | 3 | 0 |
| shafts T8r0.5 | 2 | +0.6 | +1.3 | **pass** | 2 | 0 |
| shafts T8r1 | 2 | +2.7 | +2.8 | **pass** | 0 | 0 |
| shafts T8r2 | 2 | +3.2 | +3.9 | **pass** | 0 | 0 |

**All: 210 runs, 0 outside −5 … +6 %.**

35 re-tessellations, 3337 s total.
