# stressbench — local surface-stress accuracy benchmark: results

Living results file for the stressbench programme (spec: `reports/Local stress accuracy methods
benchmark.md`, notes in `research_notes/Local stress accuracy methods benchmark/`). Branch
`stressbench`. Every number here is reproducible with the commands in §0. Raw per-run tables (with
n, p99.9, p99, hot-spot location and path-L2 columns) are in `docs/stressbench-out/*.md`, images in
`docs/stressbench-img/`, and every metric is an `I` row in
`crates/filasim-core/tests/stressbench-baseline.tsv` (no `Q` rows yet: a method has to ship first).

**State (2026-10-05): Phase A, Phase B and Stage 1 (A1) complete; STOPPED for the Stage-2
decision (§10.9).** Stage 1 in one line: A1 as specified fails, the amended A1u (displacement-based,
equilibrated) is the best reader from ≈ 4 cells per feature radius, and **the shipping §27 box read
with A1u puts every fillet within ±4.6 % (18/18 load cases) from print-resolution drivers**: B5's
gate met without Q2.
**Addendum (2026-10-05, §11): Stefan's Ansys hook study.** The model matches Ansys (stiffness within
±1.5 %). At this gently curved, chamfered hot spot the error at print resolution is grid-placement
noise of ±3–5 % that lives in the solved field. The default display reads −2 … −6 % on average
(worst −11 %). The §27 box read with the shell reader is the only placement-proof configuration
(−2.3 … +2.8 % over 30 runs). A1u over-reads +5 % in the box at chamfer creases, and the probe
card's raw-cell headline reads +3 … +47 %.
**Addendum (2026-10-05, §12): Stage 1.5.** A1u over-reads sharp edges by up to +19 % in the box; a
pre-registered crease rule, **A1eq** (edge-aware curvature + quadratic at creases), reads −4.4 …
+5.9 % in the box over 120 runs on three part families (shaft fillets unchanged, hook, new exact
T12 bars). That is the amended Stage-2 recommendation (§12.5); STOP stands.
**Addendum (2026-10-05, §13): Stefan's grooved shaft (r 0.5 groove; bending, tension, torsion), A1eq's
first held-out part.** An in-house axisymmetric reference (GCI ≤ 0.007 %) shows Stefan's tet mesh
converged for tension and torsion (≤ 0.3 %) and both Ansys meshes about 2 % off in bending. The
default display misses the groove at print resolution (−35 … −53 %). In the §27 box A1eq is again
the best reader by far (the shells read 6–27 % low), but it **fails the pre-registered −5 % floor**:
−9.8 % at 4 box cells per radius and −6.1 % at 8, both in bending and only at some placements.
That is a resolution limit, not the crease rule. The Stage-2 recommendation now needs a resolution
gate or B5 (§13.6); STOP stands.
**Addendum (2026-10-05, §14): Stage-2 feasibility.** A gated deeper box (shipping `submodel::refine`,
nested or refine 8, triggered by A1eq's own curvature estimate) passes the −5 … +6 % rule on all 90
groove runs, **provided the scored face is tessellated finer than the box cell**. With the app's 15°
facets the deep boxes read the facets (up to +11.5 %). B5 (Q2 in the box) is feasible only as
research: E0.7's unstabilised Q2 lost to Q1, stabilisation is unproven for peak stress, and at box
scale it would save seconds. Recommendation: option 1 plus per-face re-tessellation (§14.4); STOP
stands.
**Addendum (2026-10-06, §15): Stage 2 built (DESIGN §28) and validated by the pre-registered
rule: the seen families pass, the held-out part FAILS at the coarse driver.** The deep probe
(A1eq headline, gate at 10 box cells per radius, one nested box, per-face re-tessellation through
meshStep 0.1.2) reads all 210 seen-family runs within −3.3 … +5.5 %. That includes Stefan's groove at
both drivers, the §13 failure. The held-out U-notched shaft passes all 45 runs at driver 0.25.
At driver 0.5 it fails 31 of 45, down to −49 %. The cause is not the reader, the gate or the box: the 0.8 mm
notch gap is 1.6 global cells wide, and at most placements the global voxel model bridges it with
32 %-occupied cells. The box is then driven by the displacements of an almost un-notched shaft. The
shipped diagnostics do not flag it (cut-face disagreement 8–9 %, under the 15 % limit). STOP for
Stefan's decision (§15.5).
No production solver/optimizer code was changed (`git diff master -- crates/filasim-core/src
crates/filasim-wasm web` touches only `src/bin/`: the new `stressbench` binary and the
`solvebench --mem` flag). `regbench --check`: PASS (see §7 for a pre-existing baseline drift).

## 0. How to run

```bash
cargo build --release -p filasim-core --bin stressbench
B=crates/filasim-core/tests/stressbench-baseline.tsv
S=./target/release/stressbench
$S ref-validate                         # analytic checks of the axisymmetric reference solver
$S ref-shaft --levels 3 --save $B       # E0.1: T7/T8 extrapolated references
$S shaft T7real T7syn --save $B         # T7 status-quo ladders + images
$S shaft T8r0.5 T8r1 T8r2 --h 0.8,0.4,0.2 --save $B
$S plate T2 T3t0.8 T3t1.2 T3t2.4 T4 --save $B   # 3-D Q2 references + ladders + images
$S cases T5 T9 T10 T11 hook --save $B
$S e0 2 3a 3b 4 5 6 7 --save $B         # Stage-0 falsifiers (E0.7 runs with --nu 0.35)
$S determinism --save $B
$S reliability target/stressbench-geom/abc --save $B
# Stage 1 (A1 / A1u / A1h / A3 are readers in every runner above)
$S s1box T7real T7syn T8r0.5 T8r1 T8r2 --save $B   # §27 box + A1u
# §11: Stefan's Ansys hook study (von Mises; needs target/stressbench-geom/hook.bin/.faces)
$S hookansys --save $B                             # ladder 1…0.18, box, placement at 0.5 / 0.25
$S hookansys --h 1.0,0.7,0.35 --box "" --place 1.0,0.7,0.35 --out hook_ansys_place_coarse.md --save $B
$S hookboxplace --h 0.5,0.25 --save $B             # §27 box over 15 placements
$S hookcrease                                      # A1u at the chamfer crease
# §12: Stage 1.5, A1u at sharp edges (A1e / A1es / A1eq are readers like the others)
$S t12 --h 0.5,0.25 --save $B                      # bars in pure oblique bending, exact
$S s15shafts --save $B                             # shaft fillets in the box, regression
$S hookboxplace --h 0.5,0.25 --edges --save $B     # hook box over placements, candidates
$S s15img                                          # hook box images with the candidates
# §13: Stefan's grooved shaft (needs target/stressbench-geom/groove.bin/.faces:
#   node scripts/stressbench/tess-variants.mjs shaftWithGroove.step target/stressbench-geom groove=auto)
$S grooveref --levels 4 --save $B                  # axisymmetric reference vs the Ansys meshes
$S groove --place "" --save $B                     # ladder 1…0.125 × 3 LCs, box at 0.5/0.35/0.25
$S groove --h "" --box "" --out groove_place.md --save $B   # 15 placements × 3 LCs at 0.5 / 0.25
# §14: Stage-2 feasibility (5° / 2° tessellations: tess-variants.mjs ... groove_n5=0.001,5,0.25,0 groove_n2=0.0005,2,0.25,0)
$S s2groove --geom groove --out s2_groove.md --save $B        # r4 / r8 / r8s / nested boxes, app facets
$S s2groove --geom groove_n5 --out s2_groove_n5.md --save $B  # same, 5° facets
$S s2groove --geom groove_n2 --keys off000,rx22 --out s2_tess_groove_n2.md
$S s2gate                                                     # gate signal on the hook
# §15: Stage 2 (DESIGN §28). meshStep >= 0.1.2 source next to this repo (../meshStep, branch face-overrides)
$S port --save $B                                    # port fidelity: bench A1eq vs filasim_core::surfrecover
node scripts/stressbench/gen-unotch-step.mjs target/stressbench-geom/unotch.step 16 2 0.4 25 50   # held-out part
$S unotchref --levels 4                              # its axisymmetric reference
$S s28 --fam shafts,hook,t12,groove --out s28_seen.md --save $B   # §28.3, seen families
$S s28 --fam unotch --out s28_unotch.md --save $B                 # §28.3, held out
$S s28diag --h 0.5                                   # why the U-notch fails at driver 0.5
# §16: the thin-gap flag (DESIGN §28.6 / §28.7)
node scripts/stressbench/gen-unotch-step.mjs target/stressbench-geom/vnotch.step 20 3 0.5 25 50 10   # held-out V-notch
$S vnotchref --levels 3                              # 0° mesher check, STEP volume, reference
$S s28bodies                                         # rule 2: a pin in a bore (two bodies)
$S s28 --fam vnotch --h 0.5,0.3 --out s28_vnotch.md --save $B     # §28.7, held out
$S s28 --fam shafts,hook,t12,groove,unotch --out s28_flags_seen.md --save $B   # flags on the seen families
node scripts/stressbench/deep-step-check.mjs shaftWithGroove.step 54 56 0.5 25,5.5,0 11309.7,0,0 288.954   # wasm + meshStep end to end
STRESSBENCH_THREADS=1 $S a1cost --save $B          # single-thread A1u cost
$S a1sweep 1; $S a1sweep 2; $S a1audit; $S a1exact  # A1 tuning and diagnostics
$S a1u; $S a1shaft T8r2 --lc tension --h 0.8,0.4,0.2   # A1u tuning (T1 + T8 r/d 0.2)
cargo run --release -p filasim-core --bin solvebench -- beam hook benchy --cells 100000,300000,1000000 --mem
node scripts/stressbench/wasm-mode.mjs krsh=roundbar.bin h=0.5,0.25   # needs the built wasm bundle
```

Geometry inputs (regenerable, not committed): `roundbar.bin` (repo root:
`node web/scripts/tessellate-step.mjs roundbarwithstep.step roundbar.bin`);
`target/stressbench-geom/t8_r{0.5,1,2}.{step,bin}` (`node scripts/stressbench/gen-shaft-step.mjs
<out.step> 15 10 r 20 50`, then `tessellate-step.mjs`: no CAD tool (CadQuery/build123d/FreeCAD/
OpenSCAD) is installed, so new STEP geometry is made by parameter substitution into the
`roundbarwithstep.step` B-rep topology, which is exactly the T8 topology, and goes through the
browser's own meshStep path); `kirsch-q.bin` (`tessellate-step.mjs KischPlateWHole_quater.step`);
`hook.bin/.faces` and the E0.6 variants (`scripts/stressbench/tess-variants.mjs`); the ABC corpus
(`scripts/stressbench/tess-corpus.mjs ../meshStep/abc_0000_step_v00 target/stressbench-geom/abc 150`).
T1, T3, T4, T5, T6, T9, T10, T11 are synthetic triangle meshes with CAD-face ids by construction and
an analytic-volume guard (an inside-out face aborts the run; it caught two of my own builders).

Conventions: **signed** error in % of the reference (negative = under-read = the unsafe sign); σ₁
unless stated (handbook Kt are principal stresses; §11 reads von Mises, through the same readers in
their `Fields::new_vm` mode); E = 2400 MPa (stress is E-free; §11 uses steel, 200 GPa, for its
displacement check); ν stated per table and always equal to the reference's ν.

### The readers (one solve, many readers)

| method | what it is |
|---|---|
| `cells` | raw cell-centre σ₁ (F1 cut-decoupled, material stress), max over the cells under the feature face: the "~1–3 % raw" figure of V&V §10. **Not displayed anywhere** |
| `cellsF3` | the same after F3 surface recovery (what `tests/localrefine.rs` scores) |
| `nearest` | app display with *smoothing off* (bare wasm `Model` default): nearest-cell value at the working-mesh vertices |
| `painted` | **the web app's default display** (`smoothStress: true`, `web/src/store.ts:4479`): cell σ₁ scalar → `recover_nodal` → `sample_nodal_values` at the working-mesh vertices |
| `mapT` | `VoxelRead::shipping`: six components nodal-recovered, then principals (earlier "map on STL" tables) |
| `mapF3` | `mapT` with F3 recovery (F3 does not paint by default) |
| `shell` | §27.6 `shell_stress`, flat (one value per triangle; smoothing off) |
| `shellS` | **the surface chip as the web app draws it by default**: shell on the whole working mesh → `smooth_to_corners` (30° crease) → `corner_values` |
| `A1` | Stage 1, as specified: SPR-CX equilibrated stress recovery from clean cell centres, evaluated at the surface point (§10.1) |
| `A1u` | Stage 1, amended: equilibrated displacement recovery (PPR type) from the nodal values near the surface, evaluated at the surface point (§10.1) |
| `A1h` | Stage 1 display policy: A1u where the feature radius is resolved (ρ ≥ 3.5 cells), `shellS` below |
| `A3` | Stage 1 control: Sankar 2022 rank extrapolation of the near-boundary cell population, value only |
| `A1e` / `A1es` / `A1eq` | Stage 1.5 (§12): A1u with an edge-aware curvature estimate; crease vertices read by the cubic / from shellS / by a quadratic |

The working mesh is the app's (`capped_edges(diag/60, 160k)` for STEP-like imports). The wasm mode
(`scripts/stressbench/wasm-mode.mjs`, §5) reproduces `painted` (−35.7 %), `nearest` (−20.9 %) and
`shellS` (−19.1 %) on T7 LC2 h = 0.5 exactly through the built wasm bundle.

## 1. References (E0.1 + Phase-A reference solvers)

Two in-house reference solvers, neither linked into the product:

* `fem2d.rs`: **axisymmetric-harmonic Q9** (n = 0 sym/anti, n = 1), block-structured meshes with a
  polar layout around every arc, every node (incl. Q9 mid-sides) ON the true arc, uniform r = 2
  refinement, skyline Cholesky after RCM. Closed-form checks: tension 4.5e-8, end moment 2.2e-9,
  torsion 1.9e-12, tip shear 4.4e-4 (bounded by sampling position), Lamé 1.2e-3 at level 2.
* `fem3d.rs`: **HEX8/HEX20/HEX27** on body-fitted extruded block meshes, PCG with a two-level
  p-multigrid preconditioner (Chebyshev-Jacobi on Q2, direct skyline on the Q1 corner mesh),
  tolerance 1e-10.

A reference is accepted when its GCI ≤ 1/5 of the tolerance it must resolve (≤ 0.2 % for the 1 %
solver-vs-solver tier).

| case | geometry | reference | GCI | accepted | handbook / other code |
|---|---|---|---|---|---|
| T7 LC1 axial (ν 0.3) | Ansys bar D12/d6/r1 | S1 **65.897** MPa (Kt 1.863) | 0.001 % | yes | Ansys 65.83 (−0.10 %); Pilkey 1.707 (**−8.4 %**); Noda 1997 BFM 1.858–1.862; Pedersen 2018 1.863 |
| T7 LC2 bending 50 N | | S1 **109.059** (Kt 1.583) | 0.001 % | yes | Ansys 108.23 (−0.76 %); Pilkey 1.550 (−2.1 %) |
| T7 LC3 torsion | | S1 **29.831** (Kt 1.265, ν-free) | 0.020 % | yes | Ansys 29.92 (+0.30 %); Pilkey 1.299 (+2.7 %) |
| T7 at ν 0.35 | | 65.674 / 108.815 / 29.831 | ≤ 0.044 % | yes | |
| T8 D/d 1.5, r/d 0.05/0.10/0.20, tension | | Kt **2.692 / 2.114 / 1.703** | ≤ 0.04 % | yes | Pilkey 2.261/1.860/1.554 (**−16 / −12 / −9 %**); Noda 2.70/2.12/1.70; Pedersen 2.69/2.11/1.70 |
| T8 bending (pure moment) | | Kt **2.272 / 1.800 / 1.477** | ≤ 0.01 % | yes | Pilkey 2.169/1.743/1.467 (−4.5/−3.2/−0.7 %) |
| T2 Kirsch quarter (the repo's STEP, kirschbench BCs) | 50×50 plate, a 2.5, 8 mm effective thickness | σθθ peak **3.248** (mid-plane) | 0.13 % | yes | Heywood plane stress 3.032 is **−6.6 %** below the true 3-D peak |
| T3 thin FDM plate, t = 0.8 / 1.2 / 2.4 | 120×60, a 3 | **3.051 / 3.065 / 3.117** | ≤ 0.14 % | yes | Heywood 3.032 (−0.6 / −1.1 / −2.7 %) |
| T4 thick block, t = 12 (a/t 0.25) | | **3.177**, peak at the mid-plane | 0.12 % | yes | Heywood −4.6 % |
| T5 spherical cavity (cylinder R = H = 5a) | | σ₁ **2.109** (ν 0.35) | 0.065 % | yes | Goodier ∞-body 2.071 (−1.8 % = finite-domain effect) |
| T9 two-material plate (wall ring + skin at E, infill 0.3 E) | 60×30 quarter, t 4, w 0.8 | σθθ bore peak **4.453** | ~0.2 % | yes | no external value (first printed-part reference the project owns) |
| T10 NAFEMS LE10 (×10), σyy at D | | own ladder −5.494 / −5.460 / −5.413 **diverges** | — | **no** | NAFEMS −5.38 used (other-code, ±2–3 %); D sits on a traction-discontinuity edge |
| T1 Lamé ring, T6 cantilever | | closed form | 0 | yes | |
| T11 L corner | | singular (λ₁ = 0.5445) | — | grade growth only | |

Case contract (ref_type / ref_uncertainty / pass_tolerance): T1, T6 analytic / 0 / 5 % (engineering
tier; 2 % fatigue tier and 1 % solver-vs-solver tier reported against the same numbers); T2, T3, T4,
T5, T7, T8, T9 extrapolated (in-house, GCI as listed, all ≤ 0.2 %) / 5 %; T10 other-code (NAFEMS,
±2–3 % model form) / 5 %; T11 singular / growth exponent and location only; hook and robustness set
none (self-consistency only).

**Verdict H3 (reference error): falsified for T7/T8, but confirmed for T2.** The report's suspicion
(Pilkey 1.707 vs Ansys 1.861 in tension) resolves in favour of Ansys, by two independent published
methods and this extrapolated solution. The Pilkey shoulder-fillet fits are 8–16 % low in tension
and must not be used as references (Peterson labels chart 3.4 "approximate"; it is a Neuber ratio of
the flat-bar chart). The reference that *was* wrong is T2's: the repo graded the Kirsch quarter
plate against plane-stress Heywood, but the problem is a thick plate (frictionless z face = 8 mm
mid-plane-symmetric plate, t/a = 3.2), whose true 3-D peak is 7.1 % higher. Every published T2
error is 6–7 points too optimistic (kirschbench "−12.9 % @ 5 c/r" = **−18.7 %** vs the 3-D peak).

Restating §27/§27.6 against the new references: Ansys-based percentages move by −0.1 (LC1), −0.8
(LC2) and +0.3 (LC3) points. The §27 headline "σ₁ fillet −43.6 % → −20.3 %" (LC2, ν 0.3)
becomes **−44.0 % → −20.9 %**, and the §27.6 real-import shell at h = 0.5 bending "−11.0 %" becomes
**−11.7 %**. All Kirsch/T2-based statements move by about −6.6 points.

## 2. Status-quo ladders

### 2.1 T7 stepped bar, real meshStep import, ν = 0.3 (`shaft_T7real_T7syn.md`)

Signed peak error % at h = 1 / 0.5 / 0.25 / 0.125 (1 / 2 / 4 / 8 cells per fillet radius):

| method | LC1 axial | LC2 bending | LC3 torsion |
|---|---|---|---|
| cells (not displayed) | −28.5 / +0.1 / −2.1 / −0.4 | −46.9 / −20.9 / −4.5 / −3.6 | −25.2 / −0.6 / +5.0 / +16.4 |
| nearest (smoothing off) | −28.5 / +0.1 / −2.1 / −2.0 | −46.9 / −20.9 / −4.5 / −11.3 | −25.2 / −0.6 / +5.0 / +8.7 |
| **painted (default display)** | **−36.2 / −21.8 / −18.5 / −11.1** | **−52.4 / −35.7 / −21.5 / −14.9** | **−32.7 / −17.7 / −6.8 / −0.3** |
| mapT | −36.6 / −24.4 / −19.6 / −11.8 | −52.8 / −36.3 / −25.2 / −17.0 | −34.3 / −18.7 / −7.7 / −1.0 |
| mapF3 | −57.7 / −44.4 / −32.2 / −20.9 | −70.0 / −50.0 / −32.2 / −22.0 | −60.1 / −39.1 / −19.2 / −10.4 |
| cellsF3 (localrefine metric) | −49.5 / −40.0 / −30.5 / −17.9 | −60.9 / −44.1 / −30.3 / −18.4 | −44.6 / −25.9 / −14.1 / −7.6 |
| shell (flat) | −21.7 / −5.3 / −8.2 / +5.2 | −29.5 / −11.7 / −10.3 / +4.2 | +9.9 / +9.0 / +10.4 / +6.9 |
| **shellS (default surface chip)** | −24.4 / −14.5 / −11.3 / −1.9 | −34.8 / −19.1 / −12.9 / −3.4 | −0.3 / −3.2 / −0.4 / +0.4 |

Observed order (last three rungs): painted LC2 p = 1.10, Richardson limit **−9.1 %**; painted LC1
diverges in the tail; LC3 p = 0.75; shellS LC3 p = 1.84, limit +0.65 %. Traction residual
‖σ·n‖/σ_ref on the (traction-free) fillet, mapT: RMS 10–17 % at h = 1 falling to 6–8 % at
h = 0.125, MAX 17–27 % and not converging (shell: 0 by construction). **No displayed status-quo reading is in the asymptotic range on
four rungs, and the painted LC2 ladder extrapolates to a non-zero limit (−9 %): a floor** (§3.2,
E0.3a). Cost per rung (16 threads): 9 k / 74 k / 553 k / 4.4 M cells, 0.3 / 1.0 / 5–6 / 50–56 s solve,
48–170 MGCG iterations at tol 1e-8. Hot-spot location error (max over LCs and rungs): shell 0.8 and shellS 0.7 cells; painted / nearest / mapT up to **3 cells** and raw cells 3.5. The cell-based readers break the > 1 cell flag.

T7 synthetic `revolve(240, 64)`: painted LC2 −52.4 / −35.5 / −18.5 / −12.2; flat shell LC2
−25.4 / −1.2 / +9.6 / +17.7 (diverges upward, §27.6's finding, explained in E0.6).

![T7real LC2 h=0.5](stressbench-img/T7real_LC2_h0.5.png)

Images for every rung and LC: `stressbench-img/T7{real,syn}_LC{1,2,3}_h{1,0.5,0.25,0.125}.png`
(reference + nearest / painted / mapT / shell / shellS on one banded scale, unrolled fillet, and σ₁
along the hot-spot meridian).

### 2.2 T8 cells-per-fillet-radius scaling law (`shaft_T8r0.5_T8r1_T8r2.md`)

Real meshStep tessellations of D/d = 1.5 shafts, h = 0.8 / 0.4 / 0.2. Painted error against
n = r_f / h:

| n (cells per r_f) | 0.625 | 1.25 | 2.5 | 5 | 10 |
|---|---|---|---|---|---|
| tension (r = 0.5 / 1 / 2) | −53.7 | −36.8 / −36.2 | −21.5 / −21.0 / −23.9 | −13.6 / −14.6 | −7.0 |
| bending | −61.2 | −38.8 / −44.6 | −23.1 / −24.5 / −31.5 | −16.7 / −18.0 | −10.6 |
| shellS / shell tension (r = 1) | | −29.7 (shell) | −11.3 | −1.7 | |

**The displayed error is a function of n alone** (three radii collapse on one curve): roughly −37,
−22, −14, −7 % at 1.25, 2.5, 5, 10 cells per radius, i.e. first order at best. A 5 % displayed
accuracy needs ≳ 15 cells per fillet radius; at print resolution (h 0.4–0.5 mm) that means fillets
of ≥ 6–8 mm radius.

### 2.3 Plates (`plate_T2_T3t0.8_T3t1.2_T3t2.4_T4.md`), against the 3-D references

| case | h ladder (c/a) | painted | shell | shellS | cells |
|---|---|---|---|---|---|
| T2 Kirsch quarter (8 mm thick) | 2.5 / 5 / 10 / 20 | −43.3 / −18.7 / −12.1 / −5.8 | −34.8 / −8.4 / +5.4 / +6.2 | −36.1 / −10.2 / −1.3 / +1.5 | −41.1 / −18.7 / −7.3 / +2.0 |
| T3 t = 0.8 (2/4/8 cells through t) | 7.5 / 15 / 30 | −17.9 / −8.6 / −0.0 | +1.5 / +4.2 / +12.4 | +0.1 / +3.2 / +11.2 | −13.9 / −5.3 / +4.1 |
| T3 t = 1.2 (3/6/12) | 7.5 / 15 / 30 | −25.6 / −8.5 / −0.2 | −9.0 / +4.4 / +11.8 | −10.0 / +3.2 / +11.0 | −22.1 / −5.5 / +3.9 |
| T3 t = 2.4 (6/12/24) | 7.5 / 15 / 30 | −17.7 / −8.7 / −0.3 | +0.2 / +4.3 / +11.7 | −0.9 / +2.9 / +10.9 | −13.6 / −5.7 / +3.8 |
| T4 t = 12 (interior peak) | 3 / 6 / 12 | −26.3 / −16.6 / −8.2 | −5.8 / −4.2 / +10.6 | −6.6 / −5.2 / +9.5 | −26.3 / −16.6 / −4.2 |

The shell diverges upward on every plate (+11–12 % at 30 c/a), as on the synthetic bar: the
synthetic plate tessellation has many element rows across the bore, which is E0.6's mechanism.
`painted` converges on the thin plates (30 c/a: within 0.3 %). The peak is an axis-aligned point
(θ = 90°, normal along y), the most favourable spot for a staircase.

![T2 h=0.5](stressbench-img/T2_h0.5.png)

### 2.4 Other cases (`cases_*.md`, `e0_3a.md`, `e0_4.md`)

* **T5 spherical cavity** (5 / 10 / 20 c/a): painted −11.9 / −4.0 / −0.2 (p = 1.05), shellS
  −10.2 / +2.7 / +5.4, shell −9.3 / +4.8 / +10.7, cells +3.7 / +6.6 / +8.7 (diverges upward).
* **T6 tilted cantilever** (3 / 6 cells through the 3 mm thickness): painted mean top-face error
  −37.2 / −17.9 % axis-aligned, which is the cell-centre standoff h/t (−33 / −17 %) plus HEX8
  stiffness. Orientation spread 10.5 / 5.3 points (painted), 23.5 / 12.4 (shell). Tip deflection
  −6.7 % aligned vs −25.8 % at roll 45° (h = 1): **stiffness itself is orientation-sensitive at
  3 cells through a wall.**
* **T9 two-material plate** (wall ring + skin 0.8 mm at E, infill 0.3 E; reference 4.453; 2 / 4 / 8
  cells through the wall): painted −18.6 / −9.0 / −0.5 %, cells −14.1 / −6.0 / +3.6 %, flat shell
  +2.9 / +5.4 / +12.4 % (diverges upward, as on every finely tessellated surface), shellS +0.6 /
  +3.4 / +10.8 %. With the wall resolved by ≥ 8 cells the status quo is exact. At print
  resolution (2 cells) it is −19 %, the same order as on solid parts. Images:
  `stressbench-img/T9_h{0.4,0.2,0.1}.png`.
* **T10 LE10** σyy(D) vs NAFEMS −5.38: painted −25.2 / −15.2 / −9.3 % (h 1 / 0.5 / 0.25), shell
  (inner face, nearest D) −10.0 / −7.4 / −5.1 %.
* **T11 L corner**: painted growth 1.45 / 1.26 per halving (exact 1.37), peak ≤ 2 cells from the
  corner, no NaN. Sane.
* **CNCKTestHook** (solid / as printed, h 0.6 / 0.3 / 0.15, no reference): solid painted 27.8 /
  28.7 / 31.0 MPa while `surface_band` reports "resolved" (band 0.044) at h = 0.6, so **the
  band calibration under-states the remaining error on a real part** (claimed +2…+4 % for
  "resolved"; the peak still moves +11 %). As printed: painted 47.8 → 58.6 MPa from h 0.6 → 0.3
  (+23 %); mottling RMS 3–6 % within 5 mm of the hot spot.

## 3. Stage 0 falsifiers

### 3.1 E0.2: read-back vs discretisation (H1) (`e0_2.md`)

Real import, coarse h_c = 0.25 (4 c/r_f), shipping `submodel::refine` at refine 4 (h_f = 0.0625,
16 c/r_f, 314 k sub cells, slip ≤ 2e-5, cut-face agreement 2–5 %), the same reader code on the same
305 fillet triangles:

| LC | reader | Rc(Uc) status quo | (a1) Rc(I·Uf) | (a2) Uf σ at coarse centres | (b) Rf(P·Uc) | Rf(Uf) submodel |
|---|---|---|---|---|---|---|
| LC1 | painted | −19.3 | **−15.8** | −17.2 | +36.7 | −6.5 |
| LC2 | painted | −21.5 | **−19.5** | −23.9 | +39.5 | −9.0 |
| LC2 | cells | −4.5 | −6.0 | −4.7 | +78.8 | +5.0 |
| LC2 | shell | −10.3 | −9.4 | — | +16.1 | −1.4 |
| LC3 | painted | −7.1 | −9.1 | −9.2 | +46.5 | +1.0 |

(a) reproduces 73–125 % of the coarse-vs-fine gap; (b) does not, it over-reads by +37 … +99 %. The
coarse displacement field is accurate at its own cell centres and badly wrong (spurious trilinear
in-cell gradients near cut cells) everywhere else. The largest single loss is between the raw cell
maximum and the painted value at the same h (LC2: −4.5 % → −21.5 %): nodal averaging and vertex
interpolation smear a peak about 1.5 cells wide.

![E0.2 LC2](stressbench-img/E0.2_LC2.png)

### 3.2 E0.3: ersatz / staircase (H2) (`e0_3a.md`, `e0_3b.md`)

* **E0.3b convention sweep** (floor 0.15 → 0.25 / 0.35 / 0.5, no-floor inflate, centre-occ,
  centre-full, majority) on the T7 fillet: the painted peak moves by **±3 points** (LC2 h = 0.5:
  −33.5 … −36.8 %; h = 0.25: −20.3 … −22.9 %); only "inflate without floor" helps (+10 points at
  h = 0.5). The cut-cell *convention* is not the mechanism. `nearest`/`cells` (−30 … +18 %) and
  the shell (−17 … +57 %!) are very convention-sensitive.
* **E0.3a smooth controls.** Convex surfaces converge: round cantilever painted mean −8.3 / −2.8 /
  −1.0 % at 5 / 10 / 20 c/r, tube +1…+3 %. **The concave traction-free bore of the Lamé ring (T1,
  tension on the outer face, exact σθ(a) = 2.667) does not**: painted mean −7.4 / −8.6 / −7.9 /
  −8.3 % at 5 / 10 / 20 / 40 c/a, cells −10 %, while the interior is right to ±1 % (r = 12–18 mm)
  and the load is exact. The deficit lives in the first cell layer and is self-similar under
  refinement: a **resolution-independent staircase floor of ≈ −8 % on concave curved surfaces**
  for every cell-based reader (p99 ≈ 0: it is near zero at axis-aligned spots and −10 % elsewhere).
  F3 (fit from clean interior cells only) converges to −3 %; the shell is unbiased but ±10 % noisy.
  This is the floor behind the painted T7 LC2 Richardson limit of −9 %.
* **T1p (pressurised bore)**: the shell over-reads by +23…+27 % at every h, as ν/(1−ν)·p predicts,
  because it closes with σ·n = 0 on a loaded surface. It must stay blanked on loaded faces (the app
  already masks BC triangles).

![T1 h=0.5](stressbench-img/E0.3a_T1_h0.5.png)

### 3.3 E0.4: orientation (H4) (`e0_4.md`)

T7 real import rotated 0/15/30/45° about z and y: painted peak spread **7.3 / 4.6 %** (LC1,
h 0.5 / 0.25), **9.1 / 4.6 %** (LC2); shell 17–37 %; cells/nearest 13–19 %. T6: see §2.4.

![E0.4 LC2](stressbench-img/E0.4_LC2_h0.5.png)

### 3.4 E0.5: exact cut-cell operator in the submodel box (`e0_5.md`)

The harness replicates the shipping solid-box solve **bit-exactly** (max|Δu| = 0), then attaches
`SolverCache::set_cut` (exact 24×24 cut-cell matrices, depth-4 moments of the exact CAD solid):

| | painted Δ (points) | mapT Δ | cells Δ | shell Δ |
|---|---|---|---|---|
| box, h 0.5 → 0.125 | +1.7 / +1.7 / +0.3 (LC1/2/3) | +2.0 / +3.2 / +0.4 | +14.4 / +3.6 / −5.8 | −4.0 / −7.4 / −3.4 |
| box, h 0.25 → 0.0625 | +2.5 / +2.2 / +0.4 | +3.4 / +3.1 / +0.4 | +5.1 / +8.3 / +1.2 | −1.1 / −0.5 / −0.5 |
| global h = 0.5 | +4.8 / +4.4 / +4.1 | +4.5 / +4.3 / +3.7 | | |

The prediction "no change in the painted peak" is falsified, but only weakly. An exact stiffness
recovers about 2 points in the box and 4–5 points at print resolution (10–20 % of the deficit).
MGCG iterations are unchanged.

### 3.5 E0.6: shell tessellation sensitivity (`e0_6.md`)

One solve, many tessellations of `roundbarwithstep.step` (meshStep surfaceDeviation 0.001–0.05,
maxEdge 0.25–2, normalDeviation 5°, remesh) plus synthetic meshes. **The flat-shell peak is set by
the number of element rows across the fillet**: meshStep auto has 12 rows (meridional edge 0.131 mm);
a synthetic mesh with the same 12 rows reproduces it exactly (LC2: −11.6 / −10.1 / +4.2 vs −11.7 /
−10.3 / +4.2 at h 0.5 / 0.25 / 0.125), whatever its circumferential size (4× range, zero effect);
27 rows read +12.5 % and 96 rows +18.3 % at h = 0.125. The "13-point real-vs-synthetic gap" is
explained: meshStep's coarse meridional tessellation acts as a smoothing filter. The +5 % headline
moves by 8–14 points with tessellation settings, so it is not a property of the method.

### 3.6 E0.7: order arm, HEX20/HEX27 on the T2 voxel lattice (`e0_7.md`)

Same lattice as the production grid (aligned with the symmetry planes, exact symmetry
constraints), σθθ read **at** the bore surface, 5 cells/radius, against the 3-D reference:

| element | at the peak point, ersatz | at the peak point, FCM (quadrature-converged) | path RMS along the bore (FCM) |
|---|---|---|---|
| HEX8 | −2.9 % | +3.4 % | 8.3 % |
| HEX20 | −15.0 % | −6.1 % | 6.1–7.1 % |
| HEX27 | −22.3 % | −17.8 % | 9.3–10.1 % |

Maxima over the bore are dominated by cut-cell spikes (+15 … +56 %). **The collapse to ±3 % is not
confirmed.** Reading at the surface fixes most of the read-back error already at p = 1 (+3.4 % vs
−18.7 % displayed), while p = 2 with naive cut cells (ersatz or unstabilised FCM, α = 1e-4, slivers
< 0.15 dropped) is worse, not better. At 2.5 c/a HEX20/27 FCM read +3.5…+8.6 %. Caveat: a 10 c/a
rung needs a ~0.5 M-DOF coarse level that the prototype's skyline cannot factor.

![E0.7](stressbench-img/E0.7_T2_profile.png)

## 4. Pareto / cost to reach 5 / 2 / 1 % (status quo, displayed reading)

| case (reader) | 5 % | 2 % | 1 % |
|---|---|---|---|
| T7 LC2 painted | not reached (−14.9 % at 4.4 M cells / 56 s; floor −9 %) | no | no |
| T7 LC2 shellS | h = 0.125: 4.4 M cells, 60 s (−3.4 %) | no | no |
| T7 LC2 §27 box painted (4 c/r driver → 16 c/r) | not reached (−9.0 %, +314 k cells, 17–19 s wasm single-thread) | no | no |
| T7 LC2 §27 box raw cells (what the card reports) | yes: −6.2 % / +5.0 % (box 8 / 16 c/r) | no | no |
| T2 painted | h = 0.125: −5.8 % (20 c/a) | no | no |
| T3 painted | h = 0.1 (30 c/a, 8 cells through 0.8 mm) | yes (−0.0 %) | yes |
| T8 painted (any r) | ≳ 15 cells per r_f | — | — |

Pareto, T7 LC2 (real import), status quo, 16 threads native (DOF ≈ 3 × solid cells):

| configuration | DOF | wall-clock (voxelize + solve) | painted | shellS | cells (not shown) |
|---|---|---|---|---|---|
| global h = 1 | 14 k | 0.3 s | −52.4 % | −34.8 % | −46.9 % |
| global h = 0.5 | 106 k | 1.1 s | −35.7 % | −19.1 % | −20.9 % |
| global h = 0.25 | 0.83 M | 6.7 s | −21.5 % | −12.9 % | −4.5 % |
| global h = 0.125 | 6.6 M | 60 s | −14.9 % | −3.4 % | −3.6 % |
| §27 box 4 → 16 c/r (on top of h = 0.25) | +0.94 M | +17–19 s (wasm, single thread) | −9.0 % | −1.4 % (flat shell) | +5.0 % |

Signed error against DOF and against stacked wall-clock (voxelize + solve) for every rung is in the
TSV (`*.solve_s`, `*.iters`, cells in the run files). The full Pareto plots will be drawn once a
second method exists to put on them.

## 5. Cost, memory, determinism, robustness

* **Memory census** (`solvebench --mem`, OS private bytes; first measurement ever): **~200 B per
  padded node on every fixture** (dead padding is allocated). Per solid cell that is 265–654 B on
  compact parts and 1270–1700 B on the thin-shell Benchy (18 % live). At ~1 M solid cells:
  beam 259 MB, hook 483 MB, Benchy 1.19 GB private / 1.45 GB peak working set. At the 300 k Normal
  preset the Benchy needs 334 MB / 421 MB, at the edge of the ~300–450 MB iOS budget.
* **wasm mode** (built bundle, Node, single-threaded): T7 at h = 0.5: solve 3.3–4.4 s, §27 refine
  8 s, linear-memory high-water **150 MB**; h = 0.25 (553 k cells): solve 38–56 s, refine 17–19 s,
  high-water **278 MB**. Readings identical to native.
* **Determinism: the status quo is NOT bit-identical.** Displacement hashes differ across 1/2/8/16
  threads, MGCG iteration counts depend on the thread count (62/79/70 at h = 0.5), and two
  consecutive 16-thread runs differ at h = 0.25. Attribution: the voxel grid and the assembled
  problem hash identically in every run, so the nondeterminism is inside the MGCG solve
  (`solve_nodes`); the iteration count itself varies run to run at a fixed thread count (79 vs 81,
  105 vs 108), consistent with a work-stealing-dependent parallel reduction. The size is round-off:
  max|Δu|/max|u| ≤ 1.1e-7, painted peak ≤ 2.2e-7 relative. Harmless for engineering and
  for regbench's 0.5 % gate, but it contradicts the "bit-identical" claim of the 2026-07 perf round.
* **Robustness arm** (`reliability.md`): the first 98 models of the ABC chunk `abc_0000` through the
  app's meshStep path, Normal preset (~300 k active cells via `pick_voxel_size`), the solvebench
  canonical load (fix the lowest 6 % z band, push the top 6 %), tol 1e-5, 600-iteration budget.
  Classes: **ok 59 (60 %)**, invalid 11 (11 %: voxel volume off the mesh volume by > 10 %: open or
  multi-body shells), solve-diverged 28 (29 %), timeout 0. Most "diverged" models are multi-body
  ABC parts with floating bodies under the one-band canonical load, a protocol artefact, not a
  solver failure; the class is kept as measured. ABC model 00000098 never finished importing
  (meshStep at 2.3 GB for > 15 min, killed): an import-timeout class on the CAD path. Timings (all /
  all-ok): voxelize median 2.5 / 2.0 s, p90 5.9 / 4.6 s, max 17.4 / 10.4 s; solve median 11.1 /
  4.7 s, p90 31 / 22 s, max 52 / 49 s; MGCG iterations on the ok set median 135, p90 475; solve
  memory median 24 MB, max 92 MB. Shell read coverage of all triangles: median 99.9 %, p10 99.2 %,
  min 89.4 %. meshStep tessellation times were not captured this run (the manifest is written at
  the end and the run was cut by the hung model). Thingi10k is not on this machine.

## 6. Stage 0 verdict per hypothesis

| hypothesis | verdict | evidence |
|---|---|---|
| **H1** sampling standoff + first-order gradient representation | **Confirmed, dominant at print resolution.** The loss sits in the read-back chain (cell-centre sampling + nodal averaging + vertex interpolation), not in the coarse displacement | E0.2 (a) reproduces 73–125 % of the gap, (b) does not; T6 bending −37/−18 % = standoff h/t; E0.7 HEX8 read at the surface is +3.4 % vs −18.7 % displayed |
| **H2** ersatz inflation/derate of concave cut cells | **Refined.** The *convention* is not the mechanism (±3 pts). The exact cut operator is worth +2 pts in the box and +4–5 at print h. But a **staircase floor of ≈ −8 %** on concave curved surfaces persists at every h for every cell-based reader | E0.3b, E0.5, E0.3a (T1), T7 LC2 Richardson limit −9 % |
| **H3** reference error | **Falsified for T7/T8** (Ansys right, Pilkey wrong); **confirmed for T2** (plane-stress Heywood 6.6 % below the true 3-D peak) | E0.1, §1 |
| **H4** staircase / orientation aliasing | **Secondary**: 5–9 % scatter of the painted peak over orientations; large for the shell (17–37 %) and for thin-wall stiffness (tip deflection −7 … −26 % at 3 cells) | E0.4, T6 |

**Kill criterion** ("if E0.2(b) and not E0.2(a) reproduces the deficit, skip A1"): **not met**, the
opposite holds, so the recovery-first thesis survives.

**What contradicted the report.**
1. The tension reference: Ansys 1.861 is right; the Pilkey fit 1.707 is the outlier (report §1 and
   T7/T8 tables).
2. T2's reference is the one that was wrong (plane stress for a thick plate).
3. The report's observed orders (0.57 → 0.45) were computed against Ansys on mapT. Against the
   extrapolated reference, painted LC2 shows p ≈ 1.1 with a −9 % limit: the ladder is not slow, it
   converges to a floor.
4. The exact-cut prediction "no change" is falsified weakly (+2 to +5 points).
5. E0.7 (the B5 justification) failed: p = 2 on the voxel lattice with exact cut quadrature does
   not collapse the error and is worse than p = 1 read at the surface.
6. The status-quo solve is not bit-deterministic (round-off level).
7. The app's default surface chip (`shellS`, smoothed) behaves differently from the flat shell the
   §27.6 tables measured: it converges from below on the real import (−34.8 → −3.4 % LC2) and is less
   noisy.
8. The Kirsch half-cell-standoff arithmetic is re-derived exactly (−22.3 / −18.7 / −10.4 / −5.5 /
   −2.8 % at 4/5/10/20/40 c/r), but the standoff model is only part of the story: at the axis-aligned
   Kirsch peak the floor is small, which is why T2 converges while concave curved surfaces in
   general (T1) do not.

**Recommendation for Phase C.** Go to **Stage 1 (A1)**, with three amendments the evidence forces:
(i) fit only from clean / cell-centre (superconvergent) data, never from the trilinear field's
gradient near cut cells (E0.2(b)); (ii) evaluate at the true surface point with σ·n = 0 collocated on
the CAD triangles (fixes the standoff, H1) and with enough interior reach to step over the first
staircase layer (fixes the −8 % floor, T1); (iii) add T1 (traction-free Lamé bore) to the Stage-1
gates beside "T1 < 1 %", because it is the case that isolates the floor. **B5 (Stage 2) is not
justified as specified.** E0.7 says Q2 needs a stabilised cut-cell treatment (ghost penalty /
aggregation, or keeping the slivers with a robust coarse solve) before it can beat p = 1 read at the
surface; I recommend re-scoping Stage 2 after A1 is measured, with a stabilised-cut E0.7 rerun as its
entry gate.

## 7. Open risks

* **The "+0.000 % on untouched paths" gate is not measurable against the committed regbench
  baseline.** `regbench --check` on this branch passes (0.5 %), but the binned SIMP rows already
  drift −0.330 % (`opt_c_binned`, `opt_gain_vs_uniform`, `opt_maxd`) on master itself. The drift is
  reproducible over three runs, so the baseline predates later master commits. Re-save the baseline on
  `stressbench` before any Stage-1 production change.
* Peak values can be right at the wrong place: on T9 the flat shell's +2.8 % is a narrow stripe about
  2 mm from the true peak line (`T9_h0.4.png`). Hot-spot location is graded per rung on the shafts;
  the plate runner reports it only visually so far.

* T9 compares a geometric wall rule, not production's `classify_cells` skin band (which also walls
  the outer edges and the symmetry planes unless marked open); it tests the interface staircase,
  not the classifier.
* T10's own ladder diverges at D. The NAFEMS value is used, ±2–3 % model form.
* E0.7 has only the 5 c/a (+2.5 c/a trend) rungs; the 10 c/a rung needs the p-MG-onto-production
  coarse level (Stage-2 infrastructure).
* The hook as-printed band = 0 is because the bench's band uses the material-blind F3; the shipping
  band uses `recover_surface_material` (to be re-run with that variant).
* Thingi10k is not available on this machine; the robustness arm uses ABC STEP models only.

## 8. Phase A coverage

| item | status |
|---|---|
| harness (TSV contract, disk-cached geometry, one-solve-many-readers, KRSH, h-ladders + percentiles, volume guard, face classification by geometry, images) | done |
| metrics 1–14 | meshing time & reliability (voxelize/solve/tessellate distributions, success classes; SJ = 1 by construction, the in-house Verdict SJ lands with D1), solve time & iterations (native + wasm), memory (native + wasm), signed peak + percentiles, path-L2 + traction residual, order/GCI, hot-spot location, orientation spread, thin-wall ladder (T3, tube, T6), FDM (T9, hook as printed), compatibility (status quo: trivially compatible, nothing changed), determinism, mottling/band calibration (hook): all measured |
| T1–T11 + hook + solvebench fixtures | all run (T10 reference not accepted, see §1) |
| references needing a solver (T4, T7, T8, T9, T10, plus T2/T3/T5) | done (T10 diverges) |
| E0.1–E0.7 | done |

## 9. Stage-0 decision

Taken 2026-10-05: proceed as recommended in §6. Stage 1 (A1) was executed with the §6 amendments;
results in §10. stressbench log pointer appended to DESIGN.md (no §28 proposal).

## 10. Stage 1: A1, equilibrated CAD-surface recovery (2026-10-05)

**State: Stage 1 measured; STOPPED for the Stage-2 decision (§10.9).** No shipping path changed:
A1, A1u, A1h and A3 live in the bench (`src/bin/stressbench/a1.rs`, `a1u.rs`, readers `A1`, `A1u`,
`A1h`, `A3`). No library code changed, so `regbench --check` cannot move (§10.8).

### 10.1 What was built

| reader | what it is |
|---|---|
| `A1` | the spec's SPR-CX recovery, clean-room from Ródenas 2007 / González-Estrada 2012-13: quadratic stress patch around the surface point fitted to **clean cell-centre tensors** (full cell, all 6 face-neighbours full), internal equilibrium and Beltrami–Michell compatibility imposed **exactly** (constant null-space basis, 42 of 60 coefficients free), σ·n = 0 collocated on the free CAD triangles (vertex-normal blended, ½-cell sub-sampling), evaluated **at the surface point**, closed-form traction projection there. Tuned form: one boundary per patch (30° normal cone, the SPR-CX rule), 1-cell collocation Gaussian, β = 1 |
| `A1u` | **the amended A1** (PPR-type): a cubic **displacement** polynomial fitted to the nodal displacement VALUES around the surface point (never the trilinear in-cell gradients, E0.2), nodes weighted by (mean adjacent occupancy)⁴, Navier's equation imposed exactly (48 of 60 free), σ(u)·n = 0 collocated as in A1, differentiated at the surface point, projected. Patch radius curvature-adaptive: 0.3·ρ clamped to [2.5, 4.5] cells, ρ the local surface radius of curvature from the CAD normals. Post-lock amendment (§10.4): the reading is averaged over a ¾-cell ring in the tangent plane where ρ ≥ 6 cells (ring ≤ ρ/8) |
| `A1h` | display policy: A1u where the local curvature radius is resolved (ρ ≥ 3.5 cells), the default surface chip (`shellS`) below |
| `A3` | control arm: Sankar et al. 2022 rank extrapolation of the near-boundary cell population (sort 1/σ, drop 30 %, z-score knee 8, line to rank 0); value only |

Unit tests: A1 reproduces bending exactly; A1u reproduces tension + pure bending (an exact 3-D
elastic field) exactly on a free face; null-space dimensions; A1u parallel = serial bit for bit.

### 10.2 Protocol

Tuning set ONLY: T1 traction-free Lamé bore (FE data, plus exact-data controls), round
cantilever, Ø20×2 tube, and T8 r/d 0.2 tension. Everything else is held out and was run after the
configuration was locked: T2–T5, T7 real + synthetic (all LCs), T8 r/d 0.05 / 0.10 and all bending,
T9, T10, T11, hook, E0.4, E0.6. Full tuning trail: `stressbench-out/a1_tuning.md`.

### 10.3 Why A1 as specified fails

Four measurements, in the order they were made:

1. **Multi-face over-constraint.** With σ·n = 0 collocated on every free face inside the patch,
   a fillet patch also zeroes traction on the shoulder face and the cylinder 1–2 mm away; a
   quadratic cannot carry a peak between three free faces: T8 r/d 0.2 tension −78 / −50 / −16 %
   at 2.5 / 5 / 10 c/r, T7 real −85 % at 2 c/r. The SPR-CX rule (one boundary per patch,
   implemented as a 30° normal cone) recovers part of it.
2. **The clean data are clean** (T1 audit, raw cell-centre σθ vs Lamé AT the centre): depth ≥ 1
   cells are within ±1–2 % right up to the cut layer; full cells touching the cut read +1…+5 %
   (high, not low). The −8 % floor of the status quo is made in the cut cells and by sampling.
3. **With exact data the machinery converges** (Lamé tensors at the clean-cell centres):
   −0.08 % at 40 c/a, −0.8 % at 20, −7.6 % at 10. But the traction constraint **hurts even with
   exact data** at coarse h (β = 0: −2.6 % vs β = 10: −7.6 % at 10 c/a): on a curved free surface
   equilibrium ties σθ to ∂σ_r/∂n, so the extrapolation error of σ_r near the surface is fed
   into σθ, amplified by ≈ a/h.
4. **The data are too deep.** Clean cells sit ≥ 1.5 h inside the surface; at print resolution
   (2–5 c/r) that is a whole fillet radius. Best A1 on T8 r/d 0.2 tension: −31 / −19 / −5 %
   (β = 0), against the shell's −8 / −7 / +8 %. A1 as specified cannot beat the shell at print
   resolution. This is a property of the data, not of the fit.

The amendment follows from E0.2: the coarse solution's nodal **values** are good where its in-cell
**gradients** near cut cells are not. A1u fits values near the surface (the information the shell
uses) with an equilibrated, curvature-capable, smoothed fit instead of a two-depth linear
extrapolation. With exact Lamé displacements it is exact (≤ 0.03 % at every h); with the FE field
the mean bias is gone and what remains is near-surface noise, which the node weighting and the
adaptive radius trade against model error (tuning trail rounds 2–4).

### 10.4 The post-lock amendment: max-over-noise

The first held-out pass (T7, locked configuration) showed A1u's MAX reading +3.9 / +4.7 / +5.0 % at
8 c/r on the real import while its p99 was −2…+1 % and its path-L2 ≈ 2 %; on the 30 720-triangle
synthetic fillet the max reached +8.5 / +9.1 % at 8 c/r. The recovered field carries a per-cell
noise of ≈ 2 % (the staircase pattern of the near-surface nodes, measured on T1), and the maximum
over thousands of vertices climbs with their number (√ln N): the same mechanism that sends the
shell to +16…+18 % there, at half the amplitude. The remedy follows from that diagnosis, not from a
fit: average the reading over a ring of ¾ cell in the tangent plane (≈ two noise correlation
lengths), but only where the ring is small against the feature (ring ≤ ρ/8, i.e. ρ ≥ 6 cells), so an
under-resolved peak is not shaved (a fixed ring costs 3.6 points at 5 c/r on T8 r/d 0.2). Effect,
measured on the tuning case and on T7syn before adoption:

| | T8 r/d 0.2 tension 2.5 / 5 / 10 c/r | T7syn LC1 4 / 8 c/r | T7syn LC2 4 / 8 c/r |
|---|---|---|---|
| A1u locked | −19.2 / −4.7 / +0.4 | +2.9 / +8.5 | +3.8 / +9.1 |
| fixed ¾-cell ring | −25.4 / −8.3 / −0.8 | −2.8 / +5.1 | −3.0 / +5.5 |
| **gated ring (adopted)** | −19.2 / −4.7 / −0.8 | +2.9 / +5.1 | +3.8 / +5.5 |

Everything below is the final configuration (one build, one battery, 2026-10-05), unless a column
says "locked".

### 10.5 Held-out results on the global field

**T7 stepped bar, real meshStep import** (`shaft_T7real_T7syn.md`), signed peak error % at
1 / 2 / 4 / 8 cells per fillet radius:

| reader | LC1 axial | LC2 bending | LC3 torsion |
|---|---|---|---|
| painted (default display) | −36.2 / −21.8 / −18.4 / −11.1 | −52.4 / −35.7 / −21.5 / −14.9 | −32.7 / −17.7 / −6.8 / −0.3 |
| shell (flat) | −21.6 / −5.3 / −8.2 / +5.2 | −29.5 / −11.7 / −10.3 / +4.2 | +9.9 / +9.0 / +10.4 / +6.9 |
| shellS (default chip) | −24.4 / −14.5 / −11.3 / −1.9 | −34.8 / −19.1 / −12.9 / −3.4 | −0.3 / −3.2 / −0.4 / +0.3 |
| A1 (as specified, tuned) | −66.7 / −52.5 / −28.4 / −7.5 | −72.4 / −55.1 / −27.6 / −7.0 | −54.7 / −32.0 / −9.4 / −3.1 |
| **A1u** | −49.1 / −27.8 / **−4.2 / +0.4** | −53.9 / −30.7 / **−5.4 / +1.1** | −27.4 / −10.4 / **−1.4 / +2.2** |
| **A1h** (shellS below 3.5 c/r) | −24.4 / −14.5 / −4.2 / +0.4 | −34.8 / −19.1 / −5.4 / +1.1 | −0.3 / −3.2 / −1.4 / +2.2 |
| A3 (control, value only) | −29.2 / −3.5 / −1.9 / −0.9 | — / −20.6 / −13.7 / −3.4 | −22.7 / −3.4 / +3.3 / +8.8 |

Path-L2 along the hot-spot meridian (% of the reference peak), 4 / 8 c/r:

| | LC1 | LC2 | LC3 |
|---|---|---|---|
| painted | 11.2 / 7.1 | 14.8 / 9.8 | 7.2 / 3.8 |
| shell | 10.1 / 5.3 | 7.9 / 4.7 | 4.8 / 3.0 |
| **A1u** | **4.4 / 2.7** | **3.0 / 1.8** | **2.2 / 1.4** |

A1u observed order (last three rungs) p = 2.35 / 1.96 / 1.29, Richardson limit +1.5 / +3.4 / +4.8 %;
p99 at 8 c/r −2.1 / −5.8 / −0.3 %; hot-spot location ≤ 0.67 cells on every rung (painted up to 3).
On the synthetic fine tessellation (T7syn) A1u reads +2.9 / +5.1, +3.8 / +5.5, +3.8 / +3.5 % at 4 / 8
c/r with path-L2 1.0–2.0 % (flat shell +15.7 / +16.2, +9.6 / +17.7, +16.3 / +17.6; shellS +9.0 / +14.2,
+7.8 / +15.4, +13.1 / +15.9).

What this says: **A1u is the most accurate reader of the field from 4 c/r up** (path-L2 2–4 %, 2–5×
better than any status-quo reader) **and of the peak at 4–8 c/r** (−5.4 … +2.2 % against −13…+10 %
for the shells and −22…−0.3 % painted). **At 1–2 c/r it is worse than both shells**: the fit cannot
see a peak 1–2 cells wide; nothing fitted to this solve can (§10.3). A1h takes the default chip's
value there, so it is never worse than today's display and much better from 4 c/r.

![T7real LC2 h=0.25: reference, the status-quo readers, A1 and A1u on one scale](stressbench-img/T7real_LC2_h0.25.png)

Every rung and load case: `stressbench-img/T7{real,syn}_LC{1,2,3}_h{1,0.5,0.25,0.125}.png`,
`T8r{0.5,1,2}_{tension,bending}_h{0.8,0.4,0.2}.png` (panels: reference, nearest, painted, mapT,
shell, shellS, A1, A1u; profile along the hot-spot meridian below).

**T8 D/d 1.5 family** (`shaft_T8r0.5_T8r1_T8r2.md`; r/d 0.20 tension was the tuning case):

| r/d, load | c/r | painted | shell | shellS | **A1u** | A1h |
|---|---|---|---|---|---|---|
| 0.05 tension | 0.6 / 1.25 / 2.5 | −53.7 / −36.8 / −21.5 | −52.2 / −23.0 / −10.9 | −54.3 / −33.4 / −21.9 | −67.7 / −48.6 / −22.4 | = shellS |
| 0.05 bending | | −61.2 / −38.8 / −23.1 | −58.0 / −27.1 / −15.1 | −58.2 / −40.2 / −23.8 | −70.7 / −51.9 / −25.2 | = shellS |
| 0.10 tension | 1.25 / 2.5 / 5 | −36.2 / −21.0 / −13.6 | −29.6 / −11.3 / −1.7 | −33.5 / −18.7 / −8.5 | −45.0 / −22.8 / **−3.5** | −33.5 / −18.7 / −3.5 |
| 0.10 bending | | −44.6 / −24.5 / −16.7 | −35.2 / −17.3 / −7.1 | −38.0 / −24.0 / −12.3 | −48.5 / −27.0 / **−6.8** | −38.0 / −24.0 / −6.8 |
| 0.20 tension (tuning) | 2.5 / 5 / 10 | −23.9 / −14.6 / −7.0 | −7.8 / −7.3 / +7.9 | −16.9 / −11.3 / −4.2 | −19.1 / **−4.7 / −0.8** | −16.9 / −4.7 / −0.8 |
| 0.20 bending | | −31.5 / −18.1 / −10.7 | −12.6 / −12.3 / +5.3 | −24.0 / −14.3 / −6.5 | −23.8 / **−9.2 / −3.1** | −24.0 / −9.2 / −3.1 |

A1u's error is a function of cells per radius alone, like the status quo's, shifted: ≈ −22…−25 % at
2.5 c/r (= shellS), −3.5…−9 % at 5, −1…−3 % at 10. Painted needs ≳ 15 c/r for 5 %; A1u needs ≈ 5–7.
Observed order on r/d 0.20: 1.86 / 1.27; the r/d 0.05 / 0.10 ladders start at 0.6–1.25 c/r and are
pre-asymptotic for every reader.

**Plates** (`plate_*.md`, ν = 0.35, against the 3-D Q2 references):

| case | c/a | painted | shell | shellS | **A1u** | A1h |
|---|---|---|---|---|---|---|
| T2 Kirsch quarter (8 mm) | 2.5 / 5 / 10 / 20 | −43.3 / −18.7 / −12.1 / −5.8 | −34.8 / −8.4 / +5.4 / +6.2 | −36.1 / −10.2 / −1.3 / +1.5 | −24.7 / **+4.1 / +2.9 / +2.0** | −36.1 / +4.1 / +2.9 / +2.0 |
| T3 t = 0.8 | 7.5 / 15 / 30 | −17.9 / −8.6 / −0.0 | +1.5 / +4.2 / +12.4 | +0.1 / +3.2 / +11.2 | −6.5 / +1.6 / +4.7 | +0.1 / +3.2 / +10.7 |
| T3 t = 1.2 | 7.5 / 15 / 30 | −25.6 / −8.5 / −0.2 | −9.0 / +4.4 / +11.8 | −10.0 / +3.2 / +11.0 | −13.3 / +1.8 / +4.0 | −10.0 / +3.0 / +9.9 |
| T3 t = 2.4 | 7.5 / 15 / 30 | −17.7 / −8.7 / −0.3 | +0.2 / +4.3 / +11.7 | −0.9 / +2.9 / +10.9 | −6.0 / +0.6 / +2.2 | −1.5 / +1.0 / +6.3 |
| T4 t = 12 (interior peak) | 3 / 6 / 12 | −26.3 / −16.6 / −8.2 | −5.8 / −4.2 / +10.6 | −6.6 / −5.2 / +9.5 | −6.9 / **+0.7 / +3.1** | −6.6 / +0.7 / +3.1 |

![T2 h=0.5](stressbench-img/T2_h0.5.png)

A1u is within +4.7 % on every plate rung from 5 c/a (T2 p = 0.56, limit +0.2 %; T3 p = 1.4–2.8; T4
p = 1.6), where both shells diverge upward to +10…+12 %. A1 as specified has no reading at all on
the 0.8 mm plate (no clean cells through the wall). **A1h defect found here:** its resolution test
counts a sharp crease (bore meets the plate face) as tight curvature, so on the thin plates it hands
the bore edges to shellS and inherits its +10…+11 % over-read. The fix is to measure ρ inside the
one-boundary cone only; it was not applied in this run.

**Other held-out cases** (`cases_T5_T9_T10_T11_hook.md`, `e0_3a_4_6.md`):

* **T5 spherical cavity** (5 / 10 / 20 c/a): **A1u +0.9 / +0.3 / +0.7 %** — painted −11.9 / −4.0 /
  −0.2, shellS −10.2 / +2.7 / +5.4, shell −9.3 / +4.8 / +10.7. The best reader on every rung.
* **T9 two-material printed plate** (wall/skin at E, infill 0.3 E; 2 / 4 / 8 cells through the
  wall): A1u −6.7 / +2.5 / +3.7 % — painted −18.6 / −9.0 / −0.5, shellS +0.6 / +3.4 / +10.8. A1u's
  Navier constraint assumes one material inside the patch, so this is outside its design envelope;
  it still reads within 7 % at 2 wall cells. A1h inherits the crease defect (+9.6 % at 8 cells).
* **T1 traction-free Lamé bore** (5 / 10 / 20 / 40 c/a; tuning case): A1u mean +0.18 / +1.69 /
  +0.70 / +0.36 %, RMS 2.5 / 3.7 / 2.8 / 1.5 % — painted −7.4 / −8.6 / −7.9 / −8.3 % (the staircase
  floor), shells RMS ≈ 10 %. **The −8 % floor is gone.**
* **T1p pressurised bore** (a LOADED face): A1u −5.7 / −0.7 % at 5 / 10 c/a, where the shell
  over-reads +23 / +27 % because it imposes σ·n = 0. A1u knows the face carries a BC and does not.
* Round cantilever and Ø20×2 tube: A1u = shellS = raw cells to 0.1 point (−3.6 / −0.4 / +0.4 % and
  +3.8 / +4.6 / +4.0 %): there the solve itself is the limit, and no reader can do better.
* **T11 L corner** (singular): A1u reads the re-entrant corner as singular — peaks 10.3 / 11.9 / 15.4
  (shell 3.9 / 5.0 / 5.9), growth 1.15 / 1.30 per halving against the exact 1.37, peak ≤ 0.5 cells
  from the corner. Sane, but a display change: sharp re-entrant corners will glow much brighter.
* **E0.6 tessellation sensitivity** (14 tessellations of the same STEP read on one solve): A1u's
  peak spans **2.5 points** at 4 c/r (−5.9 … −3.4 %) and **4.3** at 8 c/r (+0.8 … +5.1 %); the flat
  shell spans 20–22 points (−10.3 … +18.3 %). A1u is essentially tessellation-independent.
* **E0.4 orientation** (7 grid orientations, T7): A1u spread 6.3 / 5.9 % (LC1, 2 / 4 c/r), 10.4 /
  11.2 % (LC2) — painted 7.3 / 4.6, 9.1 / 4.6; shellS 5.8 / 10.1, 14.4 / 10.5; shell 21.9 / 17.0,
  37.1 / 18.8. A1u is on a par with painted at 2 c/r but **twice as orientation-sensitive at 4 c/r
  on LC2** (one orientation, 45° about z, reads −11.3 % against −0.6 … −6.5 % for the rest). Open.
* T10 (LE10, σ_yy at a point) and the hook use their own readers and were not graded for A1u.

### 10.6 The decisive combination: the §27 box read with A1u (`stage1_box_*.md`)

No recovery from the global solve sees a peak 1–2 cells wide; the information is not in the field.
The shipping §27 transient box refines 4× locally, which puts a print-resolution driver's fillet at
5–20 cells per radius: exactly A1u's regime. Today the box is read with `painted` or raw `cells`.
Shipping `submodel::refine` (refine 4, box ±8 coarse cells), every reader on the box field over the
fillet triangles 2 coarse cells clear of the cut faces:

| case (driver h_c: c/r global → box) | painted in box | shellS in box | flat shell in box | **A1u in box** (locked) | painted, global, same triangles (today) |
|---|---|---|---|---|---|
| T7 real LC1 (0.5: 2 → 8) | −9.1 | −2.0 | +6.3 | **+1.8** (+4.7) | −21.8 |
| T7 real LC2 | −17.2 | −6.0 | +1.3 | **−1.6** (+1.9) | −35.7 |
| T7 real LC3 | −3.4 | −1.7 | +5.5 | **+0.6** (+3.1) | −17.7 |
| T7 real LC1 (0.25: 4 → 16) | −6.5 | −3.8 | +1.7 | **−0.8** (−1.7) | −19.3 |
| T7 real LC2 | −9.0 | −5.8 | −1.4 | **−2.2** (−3.4) | −21.5 |
| T7 real LC3 | +1.0 | −1.1 | +3.0 | **+1.3** (+0.2) | −7.1 |
| T7 syn LC1 (0.5: 2 → 8) | −11.1 | +13.5 | +15.5 | **+4.4** (+7.8) | −24.5 |
| T7 syn LC2 | −14.5 | +12.3 | +14.5 | **+2.7** (+6.2) | −35.5 |
| T7 syn LC3 | +1.0 | +14.4 | +16.1 | **+2.2** (+4.9) | −17.5 |
| T7 syn LC1 (0.25: 4 → 16) | −5.3 | +7.5 | +14.1 | **+2.7** (+0.8) | −16.3 |
| T7 syn LC2 | −7.0 | +7.9 | +10.5 | **+3.4** (+1.0) | −18.5 |
| T7 syn LC3 | +2.8 | +8.7 | +15.6 | **+4.6** (+2.4) | −6.6 |
| T8 r/d 0.05 tension (0.4: 1.25 → 5) | −15.5 | −11.9 | −1.3 | **−3.4** (−3.4) | −36.8 |
| T8 r/d 0.05 bending | −16.1 | −11.1 | −2.5 | **−4.4** (−4.4) | −38.8 |
| T8 r/d 0.10 tension (0.4: 2.5 → 10) | −10.9 | −3.5 | +6.9 | **−1.0** (−0.5) | −22.4 |
| T8 r/d 0.10 bending | −11.5 | −4.9 | +5.9 | **−0.7** (−0.3) | −24.5 |
| T8 r/d 0.20 tension (0.4: 5 → 20) | −5.7 | −3.0 | +2.7 | **−1.1** (−1.7) | −14.6 |
| T8 r/d 0.20 bending | −6.0 | −4.9 | +1.4 | **−1.8** (−2.1) | −18.0 |

**Box + A1u: −4.4 … +4.6 % on 18 of 18 load cases, five geometries, both tessellation styles**,
against −17 … +3 % for today's box read (painted) and up to +16 % for the shells on the dense
tessellation.

![T7real LC2 box from the h=0.5 driver](stressbench-img/S1box_T7real_LC2_hc0.5.png)

![T8 r/d 0.10 bending box from the h=0.4 driver](stressbench-img/S1box_T8r1_bending_hc0.4.png)

![T7syn LC2 box (dense tessellation): the shells over-read, A1u does not](stressbench-img/S1box_T7syn_LC2_hc0.5.png)

Every box case: `stressbench-img/S1box_{T7real,T7syn}_LC{1,2,3}_hc0.5.png`,
`S1box_T8r{0.5,1,2}_{tension,bending}_hc0.4.png` (the box field only; the window is clipped to the
box). Box solve 0.6–1.5 s native for 0.26–0.31 M cells (16 threads; the wasm worker measured
17–19 s for the T7 h_c = 0.25 box in §5). **This is the Stage-2 (B5) gate, "fillet error at a
print-resolution driver within ±10 % after refinement (today −20.3 %)", met with HEX8, without Q2.**

### 10.7 Cost and determinism

A1u read of the whole T7 fillet (1985 triangles, 5955 corners, context build included), native:

| field | cells | 1 thread (the wasm worker's budget) | 16 threads | shellS (any) |
|---|---|---|---|---|
| global h = 0.25 (4 c/r) | 0.28 M | 2.1 s | 0.36 s | 0.02 s |
| global h = 0.125 (8 c/r, gated average on: 7 fits per corner) | 2.2 M | 9.8 s | 1.3 s | 0.02 s |

Per corner that is 0.35–1.6 ms single-threaded; a §27 box reads ≈ 300–800 fillet triangles, so
≈ 1–4 s native single-thread against a 17–19 s wasm box solve. Two whole-grid passes in the
context (the clean-cell mask that only A1 needs, the node trust mask) dominate at large grids and
should be restricted to the patch region in a production port. A full working-mesh display (up to
≈ 80 k vertices) would be ≈ 30–130 s single-threaded: **not a global default without that
optimisation**. Determinism: each evaluation is independent, so the parallel reader is bit-identical
to the serial loop whatever the thread count (unit test); the run-to-run variation is the MGCG
solve's ≤ 1e-7 (§5).

### 10.8 Stage-1 gates

| gate (spec) | result | |
|---|---|---|
| beat the shell at print resolution on the real import | global field, 2 c/r (h 0.5): **fail** (A1u −27.8 / −30.7 / −10.4 vs flat shell −5.3 / −11.7 / +9.0); A1h ties the default chip by construction. 4 c/r: **pass** (−4.2 / −5.4 / −1.4 vs −8.2 / −10.3 / +10.4). **§27 box at a print-resolution driver: pass** (+1.8 / −1.6 / +0.6) | partial |
| do not diverge upward on the synthetic fine tessellation (+18.6 %) | A1u ≤ +5.5 % at 8 c/r global, ≤ +4.6 % in the 8–16 c/r box; no upward trend 8 → 16 c/r in the box | pass |
| p ≥ 1 on the T2 / T7 / T8 ladders | T7 2.35 / 1.96 / 1.29, T8 r/d 0.20 1.86 / 1.27, T3 1.4–2.8, T4 1.6; T2 0.56 (errors +4.1 / +2.9 / +2.0, limit +0.2 %); T8 r/d 0.05 / 0.10 pre-asymptotic (as every reader) | mostly |
| T1 error < 1 % | A1u mean +0.18 / +1.69 / +0.70 / +0.36 % at 5 / 10 / 20 / 40 c/a (painted −7.4 … −8.6): passes at three of four rungs, misses at 10 c/a on the safe side | mostly |
| `regbench --check` +0.000 % | no library code changed (`git diff master` touches only `src/bin/`); `regbench --check` PASS, all quality metrics within 0.5 % (the pre-existing −0.33 % binned-SIMP drift of §7 is unchanged) | pass |

### 10.9 Verdict and STOP: decision needed before Stage 2

* **A1 as specified is rejected on the evidence** (§10.3): its data sit too deep at print
  resolution, and its traction constraint over-constrains curved, multi-face patches.
* **A1u is the Stage-1 deliverable.** It reads the field 2–5× better than any status-quo reader
  from ≈ 4 cells per feature radius and the peak within ≈ ±5 % from 5 c/r, on every held-out case.
  It does not help at 1–2 c/r on the global field; A1h makes that a tie with today's chip.
* **The §27 box + A1u closes the print-resolution gap**: ±4.6 % on 18 of 18 load cases, against
  −17 … +3 % for today's box read. That is the result Stage 2 (B5, Q2 in the box) was meant to buy,
  obtained without new elements, without touching the solver, at the box's existing cost.

Recommendation, for Stefan's decision:

1. **Re-scope Stage 2** from "B5: Q2 + exact cut in the box" to **"A1u as the §27 box reader"**:
   move A1u into `filasim-core` (it is self-contained: ~900 lines incl. tests, no new deps), expose
   it on the wasm `Model` for the box result card, gate it with the existing smoke test, and write
   the §28 proposal for the probe card (only after approval). Expected product effect: the fillet
   number on the probe card goes from −9 … −17 % (painted in the box) to ±5 %.
2. Keep B5 as a fallback only if the box + A1u fails on parts the benches do not cover (sharp
   re-entrant edges, printed walls); E0.7's stabilised-cut rerun stays its entry gate.
3. A1h for the global display is a separate, smaller decision; it needs the crease fix (§10.5)
   and a wasm cost measurement on a whole working mesh before it can be a default.
4. B1 (EAS) for thin walls remains an independent track (T3 / T6 stiffness), unchanged by Stage 1.

**STOP.** No Stage-2 work, no production change and no §28 proposal until decided.


## 11. Stefan's Ansys hook study (2026-10-05)

**What was asked:** recreate Stefan's Ansys convergence study of the sample hook
(`20261005_Convergence.pdf`), run today's readers and the Stage-1 ones on it, do a mesh-convergence
study, then move and rotate the part to see how much the placement matters. Raw tables:
`docs/stressbench-out/hook_ansys.md` (ladder, box, placement at h = 0.5 / 0.25),
`hook_ansys_place_coarse.md` (placement at h = 1 / 0.7 / 0.35), `hook_ansys_boxplace.md` (§27 box
over placements), `hook_ansys_crease.md` (crease diagnostic). Runner: `hookcase.rs`.

### 11.1 Set-up

* **Geometry:** `CNCKTestHook.step` (the same B-rep as `hook5 v3.step`; the two files differ only in
  the header name and timestamp) through the app's own meshStep path (`hook.bin`, 21 838 triangles;
  the app's working mesh has 22 472).
* **Material:** structural steel, E = 200 GPa, ν = 0.3 (the Ansys default). Stress is E-free; E
  matters only for the displacement check.
* **BCs:** Fixed Support on STEP entity 1787 (40.000 mm², the flat top face of the hole); 100 N −Y
  Force on entity 1826 (3.1531 mm², the throat bottom). Both areas match the PDF to every printed
  digit. These are the sample model's canned BC faces.
* **Scored result** = Ansys "Equivalent Stress 2": the max **von Mises** over the throat's left
  wall. That is the vertical faces 1823 + 1752/1822 (split at z = 4.5) plus their four chamfers
  (1741/1801, 1742/1802). The scope is read off the PDF's face-on view (page 24): a strip ≈ 21 mm
  long, which is 8.7 mm (1823) + 12.5 mm (1752/1822). Every reader reports von Mises here
  (`Fields::new_vm`). The σ₁ readers used everywhere else are untouched: the T7 box bench re-runs
  bit-identically, images included.
* **Reference:** Richardson through Ansys's three tet meshes, which differ only in the element size
  at the face (1.5 / 0.8 / 0.4 mm → 11.388 / 11.487 / 11.530 MPa). That gives **11.556 MPa**,
  p = 1.42, ±0.28 %. On this reference Ansys's own meshes read −7.9 % (default 4 mm tets),
  −1.9 % (1 mm hex), −1.5 % (1.5 mm tets), −0.6 % and −0.2 % (0.8 / 0.4 mm local). Displacement
  references are the finest Ansys mesh: max |u| 0.0075299 mm, min u_y −0.0071488 mm.
* **The hot spot is a gentle bending peak, not a fillet.** It sits at the wall's apex (the thinnest
  section, s ≈ 10.7–11.4 mm along the 21.3 mm wall), on or next to the chamfer crease at
  z = 2 / 7. Ansys's Max marker sits on that crease too. The wall's plan-view radius is ≈ 13 mm,
  which is 26–52 cells at the app's presets: by the Stage-1 cells-per-radius law every modern
  reader should be within a few per cent here.
* **"Moving" the part.** `VoxelGrid::voxelize` centres the grid on the part's bounding box in X/Y
  and snaps Z to the part's bottom, so **translating the part in the app changes nothing**. What a
  move *could* change is where the grid planes fall relative to the part, which is tested directly
  as sub-cell grid offsets (8 per h). Rotations (7 per h: 10 / 22.5 / 45° in plane, stood on edge,
  30° and 45° tilts, 37° oblique) re-voxelize the rotated part with the app's rule and rotate the
  force with it. At every placement-arm h the app's own grid coincides with offset (0, 0, 0)
  (35 / 70 / 9 mm are whole multiples of h).
* **App presets on this part** (`pick_voxel_size`, 12 785 mm³ solid): preview (default, 100 k
  cells) h ≈ 0.40–0.50, normal (300 k) ≈ 0.35–0.40, fine (1 M) ≈ 0.24–0.27, depending on the
  wall snap.

### 11.2 Ladder at the app's grid placement

Peak von Mises on the scoped faces, signed error vs 11.556 MPa (%). `|u|` = error of Ansys's max
total deformation.

| h (mm) | app preset | solid cells | \|u\| % | painted (default display) | nearest (smoothing off) | shellS (surface chip) | A1u | A1h | cells (raw) | mapT | shell (flat) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1.0 | | 13 k | −0.6 | −17.0 | −7.2 | +5.1 | −3.9 | +5.1 | −7.2 | −17.3 | +12.8 |
| 0.7 | | 39 k | −1.5 | −8.5 | −0.9 | −0.5 | −3.0 | −0.5 | +7.1 | −8.8 | −0.4 |
| 0.5 | preview | 105 k | +0.9 | −4.4 | +10.9 | −1.8 | −0.3 | −1.8 | +10.9 | −5.2 | −0.5 |
| 0.35 | normal | 307 k | +0.5 | +4.0 | +9.6 | +5.4 | +6.0 | +6.0 | +15.4 | +1.6 | +7.7 |
| 0.25 | fine | 829 k | +0.6 | −4.0 | −0.4 | −2.4 | +0.2 | −1.9 | −0.1 | −4.2 | +0.4 |
| 0.18 | | 2.2 M | +0.6 | +3.6 | +26.0 | −0.7 | +3.5 | −0.6 | +26.0 | +1.5 | +3.1 |

* **The global stiffness matches Ansys.** Max |u| is within ±1.5 % from h = 1 mm down, and min u_y
  tracks it. The BC mapping (Fixed on a face → voxel nodes, Force → nodes) is equivalent to
  Ansys's.
* **No reader converges monotonically**, so Richardson through the three finest rungs is
  undefined for every reader except mapF3. painted reads −4.4 / +4.0 / −4.0 / +3.6 % at
  h = 0.5 / 0.35 / 0.25 / 0.18, and A1u reads −0.3 / +6.0 / +0.2 / +3.5 %. §11.3 explains why;
  §11.4 measures it.
* Raw cut-cell values (`cells`, and `nearest`, the display with smoothing off) are erratic,
  −7 … +26 %, and get *worse* with refinement: sliver cells.

![h = 0.5 (preview)](stressbench-img/HA_ladder_h0.5.png)

![h = 0.35 (normal)](stressbench-img/HA_ladder_h0.35.png)

![h = 0.25 (fine)](stressbench-img/HA_ladder_h0.25.png)

### 11.3 Why the ladder is not monotone: a grid-aligned wall

Over s ≈ 9.5–12.5 mm, exactly where the bending peak is, the wall normal stays within ±9° of +x.
The wall's x varies by only 0.14 mm there (apex x = 10.658 mm). The outer cut-cell layer is
therefore a 3 mm long terrace of cells whose fill fraction is set by where the grid plane falls:
32 % at h = 0.5, 45 % at 0.35, 63 % at 0.25 and 49 % at 0.18 (the 0.18 grid is centred with 0.05 mm of slack). The h = 0.35 image shows the result
as a thin hot line straight across the face at the apex, in **every** reader, A1u included. It is
in the solved displacement field, so no read-back can remove it. A sub-cell shift of the grid, or a
small rotation, moves the terrace's fill fraction and with it the peak. This is a different
mechanism from the fillet deficit of §2–§10: there the feature was under-resolved, here it is
resolved 26–52 times over and the error is staircase phase.

### 11.4 Placement: grid offsets and rotations (15 placements per h)

Each cell is mean [min … max] of the signed error (%) over 15 placements (8 sub-cell grid offsets
plus 7 rotations). The app's own grid is the offset (0, 0, 0) row. Full per-placement tables are in
`hook_ansys.md` and `hook_ansys_place_coarse.md`.

| h (mm) | max \|u\| | painted (default) | nearest (smoothing off) | shellS (surface chip) | A1u | A1h |
|---|---|---|---|---|---|---|
| 1.0 | −1.2 [−4.1 … +0.9] | −16.0 [−23.7 … −8.1] | −6.8 [−15.2 … +2.7] | +2.3 [−5.3 … +11.6] | +0.5 [−3.9 … +6.8] | +2.5 [−4.8 … +11.6] |
| 0.7 | −0.3 [−1.8 … +1.8] | −9.5 [−13.4 … −3.6] | −1.2 [−11.7 … +10.0] | +1.0 [−4.6 … +9.1] | +0.3 [−4.4 … +6.8] | +1.1 [−4.8 … +8.4] |
| 0.5 (preview) | +0.1 [−1.4 … +1.9] | −5.7 [−10.7 … −0.2] | +3.9 [−7.8 … +11.0] | +0.5 [−4.0 … +8.5] | +1.3 [−2.5 … +8.8] | +0.3 [−3.1 … +8.5] |
| 0.35 (normal) | +0.3 [−0.4 … +1.0] | −1.9 [−7.2 … +4.5] | +4.0 [−6.5 … +15.4] | +2.1 [−1.9 … +5.4] | +3.0 [−0.7 … +6.1] | +2.6 [−0.9 … +6.1] |
| 0.25 (fine) | +0.6 [−0.1 … +1.5] | −2.9 [−7.0 … +0.9] | +1.9 [−1.2 … +11.4] | +0.8 [−2.4 … +5.5] | +2.0 [+0.2 … +6.3] | +0.3 [−2.0 … +4.7] |

Standard deviation over the placements (points): painted 4.1 / 2.6 / 3.3 / 4.5 / 2.2, shellS
5.4 / 4.1 / 3.3 / 2.6 / 2.5, A1u 3.2 / 3.5 / 3.2 / 2.4 / 1.9 (h = 1 → 0.25).

* **Placement moves every reader by 6–12 points at the app's presets.** Translating the part in
  the app changes nothing. A sub-cell grid offset or a rotation does change the answer, because it
  moves the terrace of §11.3. The worst placements are in-plane rotations (h = 0.5: painted −10.7 %
  at 22.5°, A1u / shellS +8.8 / +8.5 % at 45°). Out-of-plane tilts stay inside the offset scatter.
  Stiffness does not care: max |u| stays within ±1.5 % at every placement from h = 0.5 down.
* **The convergence is in the mean, not in any one run.** painted's mean climbs from below,
  −16.0 → −9.5 → −5.7 → −1.9 → −2.9 %; its range shrinks only from 15.6 to 7.9 points. One mesh
  is not evidence (§0), and on this part one grid placement is not either.
* **painted, today's default display, is on the unsafe side at almost every placement:** mean −6 /
  −2 / −3 % and worst −11 / −7 / −7 % at preview / normal / fine. For scale, Ansys's own default
  mesh reads −7.9 %.
* **shellS and A1u are centred on the reference.** Their means are +0.5 … +3 %, slightly high from
  max-over-noise, with a 2–3.5-point std. A1u has the tighter spread at the fine preset and never
  reads low there (min +0.2 %). Neither removes the scatter: it is in the displacement field.
* `nearest` (smoothing off) and raw `cells` are erratic (−15 … +26 %) at every h.

### 11.5 The §27 box (shipping probe: refine 4, ±8 cells, clicked at the painted hot spot)

**At the app's grid placement** (`hook_ansys.md`; the click is the painted max):

| driver h | box h | cells (= probe card headline) | painted | mapT | shell | shellS | A1u |
|---|---|---|---|---|---|---|---|
| 0.5 | 0.125 | +20.1 | +0.2 | −0.5 | +3.9 | −1.5 | +5.2 |
| 0.35 | 0.0875 | +14.1 | +5.7 | +5.7 | +1.6 | −1.1 | +6.1 |
| 0.25 | 0.0625 | +15.6 | +1.5 | +1.4 | +0.1 | −1.6 | +4.6 |

**Over the 15 placements** (`hook_ansys_boxplace.md`; each box clicked at that placement's own
painted max), mean [min … max] (std):

| box reader | driver 0.5 (preview) | driver 0.25 (fine) |
|---|---|---|
| global painted, for scale | −5.7 [−10.7 … −0.2] (3.3) | −2.9 [−7.0 … +0.9] (2.2) |
| cells = **the probe card's headline** | +15.6 [+3.2 … +23.2] (6.6) | +16.9 [+6.3 … **+47.2**] (9.1) |
| painted | +0.1 [−3.0 … +5.9] (2.0) | +2.9 [−2.1 … +9.1] (2.6) |
| mapT | −0.7 [−5.9 … +5.8] (2.4) | +2.3 [−3.9 … +8.6] (2.7) |
| shell (flat) | +2.9 [−1.3 … +6.5] (1.7) | **+0.3 [−0.1 … +0.8] (0.3)** |
| shellS | **−1.0 [−2.3 … +2.8] (1.3)** | **−1.0 [−1.7 … +0.4] (0.7)** |
| A1u | +5.0 [+0.9 … +11.1] (2.1) | +4.8 [+2.2 … +8.4] (2.0) |

* **The box removes the placement scatter for the shell readers.** shellS in the box stays within
  −2.3 … +2.8 % over all 30 placement × driver runs. The flat shell stays within −0.1 … +0.8 % from
  the fine driver. The box costs 0.5–1 s.
* **The probe card's headline is the worst number in this study.** Raw scored-cell max reads
  +3 … +47 %; the +47 % is a sliver cell at a 10° rotation. This is what a user who right-clicks
  the hot spot sees today on this part.
* **A1u in the box reads +5 % high on average**, at the chamfer crease (§11.6).
* **This reverses the Stage-1 ranking.** On the shaft fillets of §10.6 the same box read
  A1u+tavg within −3.4 … +4.6 %, shellS −11.9 … +14.4 % and the flat shell −2.5 … +16.1 %. No
  box reader passes both part families yet.

![box, driver 0.5](stressbench-img/HA_box_hc0.5.png)

### 11.6 A1u at the chamfer crease

Inside the box A1u's max sits on the chamfer crease: +5.2 / +6.1 / +4.6 % at drivers
0.5 / 0.35 / 0.25, against +0.5 / +3.8 / +1.7 % in the face interior (`hook_ansys_crease.md`).
The wall meets its chamfers at exactly 30° (|n_z| = 0.5), which is both A1u's collocation-cone
half-angle and the shell's crease-smoothing threshold, so that was the first suspect. It is not
the cause:

* a 20° or 40° cone changes the crease reading by ≤ 0.9 points;
* dropping the traction constraint makes it worse (+7.0 / +9.6 / +6.4);
* projecting out **both** faces' tractions at the crease (the exact state at a convex edge is
  uniaxial along the edge, so von Mises = |t·σ·t|) raises it further, to +7.2 / +8.1 / +6.6. The
  excess is in σ_tt along the edge itself.

So it is the cubic fit extrapolating into a wedge-shaped data patch: the solid lies on one side of
two faces at once, and the curvature estimate reads the 30° normal jump as a ≈ 1-cell radius, which
pins the patch at its 2.5-cell floor. On the global field the same crease reads within 1–2 points
of the interior. This is the crease defect left open in §10.5 / §10.9, now with a mechanism. A fix (evaluate
crease vertices from the interior, or exclude the crease from the peak) is Stage-2 work; it is not
tuned here, because this hook is a held-out case.

### 11.7 What the hook says

1. **The model is reproduced.** Same faces, same areas, and the global stiffness within ±1.5 % of
   Ansys at every placement at the app's presets.
2. **Today's default display under-reads this hot spot**: −4.4 / +4.0 / −4.0 % at the app grid for
   preview / normal / fine, and −6 / −2 / −3 % mean (worst −11 / −7 / −7 %) over placements.
   The display with smoothing off and the §27 probe card's headline read high and erratically
   (card +3 … +47 %).
3. **On the global field, A1u and the surface chip (shellS) are both unbiased within the noise**
   (+0.5 … +3 % mean). A1u is slightly tighter at the fine preset. Neither beats the
   ±3–5 % grid-placement noise, because that noise is in the solved field: a wall that runs
   nearly parallel to a grid plane makes a terrace of cut cells whose fill fraction sets the peak.
4. **The §27 box read with a shell reader is the only configuration that is both accurate and
   placement-proof here**: shellS −1.0 % mean, −2.3 … +2.8 % worst, over 30 runs. The flat shell
   reads −0.1 … +0.8 % from the fine driver.
5. **A1u has a crease defect** (+5 % in the box on 30° chamfer edges). The mechanism is
   identified (§11.6), not fixed.

**Consequence for the pending Stage-2 decision (§10.9).** "A1u as the §27 box reader" needs an
amendment before it is the plan. On fillets A1u wins (±4.6 %); at this chamfered, gently curved
hot spot the shell readers win (±2.8 %) and A1u reads +5 %. The candidates are:

* (a) A1u with a crease rule: crease vertices read from the face interior, or from shellS. Gate it
  on the shaft fillets AND this hook.
* (b) Show the box's existing surface reading (§27.6, already shipped for STEP parts) as the
  card's number instead of the raw cell max.

Either way, the probe card's raw-cell headline (+3 … +47 % here) is the first thing worth changing.
That is a product decision for Stefan; nothing is changed here.

**STOP stands:** no production change, no §28 proposal.

## 12. Stage 1.5: A1u at sharp edges (2026-10-05)

**Why:** §11 left the Stage-2 recommendation with a hole. A1u in the box reads +5 % at the hook's
chamfer creases, the shell readers win there but lose on fillets, and no box reader passed both
part families. This stage is bench-only (`edges.rs`, `readers::EdgeMode`). No shipping path changed.

### 12.1 Candidates and pass rule, fixed before any run

A *crease* is a working-mesh vertex where two CAD faces' corner normals differ by more than 20°;
a tangent fillet joint is not one. All three candidates use an **edge-aware curvature estimate**:
A1u's ρ ignores collocation samples on a face that meets the evaluation face at a sharp edge, so a
crease no longer pins the patch at its 2.5-cell floor (§11.6). They differ only at crease vertices:

| reader | crease vertices read by |
|---|---|
| `A1e` | the same cubic fit |
| `A1es` | the shellS corner value |
| `A1eq` | a quadratic fit (Navier-exact, same radius rule) |

Pass rule, as stated to Stefan before the runs:

1. never below −5 % in the box on any family;
2. shaft fillets unchanged within 0.5 points;
3. then the smallest worst-case |error| wins.

The 20° threshold and the quadratic degree were not tuned. The hook is now a *seen* case for the
crease rule. The held-out guard is T12.

### 12.2 T12: bars in pure oblique bending (new, exact)

A 60 mm bar, section 10 × 6 mm, root fixed, the tip cap loaded with a linear σ_xx (16 resultant
bins; Saint-Venant restores the exact field well before the graded window x ∈ [27, 33]). The pure
bending solution is exact for any section: σ_xx is linear in (y, z) and every other component is
zero. The state is therefore uniaxial everywhere, **including on a convex edge**, so every surface
vertex has an exact reference.

* **Sections:** `sharp` (90° edges) and `chamfer30` (the hook's bevel: normal 30° from the side
  face, 1.5 × 0.87 mm).
* **Load cases:** LC-A (σ ∝ y: uniform across the side face, as on the hook) and LC-C (oblique:
  the peak on an edge with a gradient running into it — the case that punishes reading an edge
  from inside the face).
* **Placements:** 9 per h (5 sub-cell offsets, roll 15/30°, yaw 10°, 37° oblique), h = 0.5 / 0.25.
  Both the global field and the §27 box at the painted max are graded.

Peak error range over the 9 placements, **in the §27 box** (`s15_t12.md`):

| case | h | painted | shellS | A1u | A1e | A1es | A1eq |
|---|---|---|---|---|---|---|---|
| sharp LC-A | 0.5 | −2.9 … +1.2 | −1.9 … +19.1 | −1.7 … **+19.0** | −1.7 … +5.5 | −1.9 … +4.1 | −1.7 … +4.2 |
| sharp LC-A | 0.25 | −3.1 … +1.6 | −1.6 … +4.8 | −1.5 … **+19.1** | −1.5 … +6.2 | −1.6 … +4.0 | −1.5 … +4.0 |
| sharp LC-C | 0.5 | −6.1 … −0.4 | −4.3 … +12.3 | −2.6 … **+19.3** | −2.6 … +4.9 | −4.3 … +1.1 | −2.6 … +3.5 |
| sharp LC-C | 0.25 | −7.9 … −0.7 | −3.8 … −1.1 | −2.0 … **+18.3** | −2.0 … +5.6 | −3.8 … −1.1 | −2.0 … +3.6 |
| chamfer30 LC-A | 0.5 | −1.9 … +1.1 | −0.7 … +6.8 | −0.7 … +5.8 | −0.7 … +4.6 | −0.7 … +4.6 | −0.7 … +4.6 |
| chamfer30 LC-A | 0.25 | −2.1 … +0.9 | −0.8 … +2.6 | −0.8 … +3.2 | −0.8 … +3.1 | −0.8 … +3.1 | −0.8 … +3.1 |
| chamfer30 LC-C | 0.5 | −2.4 … +0.2 | −2.6 … +2.2 | −1.3 … +5.4 | −1.3 … +3.3 | −2.6 … +2.2 | −1.3 … +3.1 |
| chamfer30 LC-C | 0.25 | −3.7 … +0.2 | −2.3 … +0.8 | −1.1 … +3.4 | −1.1 … +1.4 | −2.3 … +0.8 | −1.1 … +1.1 |

Mean signed error **at the crease vertices** in the box: A1u +3.3 / +1.7 / +2.6 / +1.2 on the four
sharp rows, A1eq +1.3 / +0.3 / +0.5 / −0.2, A1es −1.5 / −1.9 / −2.7 / −3.2.

* **A1u over-reads sharp edges by up to +19 %** in the box and up to +18 % on the global field.
  The hook's +5 % was the mild 30° version of the same defect.
* **The edge-aware curvature removes most of it** (A1e ≤ +6.2 %). The quadratic at creases
  trims the rest (A1eq ≤ +4.6 %, crease mean within ±1.3 %).
* **Taking crease values from the shell (A1es) under-reads edges that carry a gradient:** crease
  mean −3 %, worst −4.3 % peak. A CST next to an edge measures the strain half a triangle inside.
* On the global field A1eq stays within −2.5 … +5.4 % on every T12 row; A1u reaches +17.8 %. The
  shell readers have single-element outliers at two rotated placements of the sharp bar (flat
  shell up to +162 %, shellS +100 %, at yaw 10° and 37° oblique), while their crease means stay
  normal. That is the shell's known tessellation sensitivity (E0.6) on this synthetic bar mesh.
  It is not attributed to the app without a meshStep-tessellated bar.

### 12.3 Shaft fillets (regression, `s15_shafts_box.md`)

All three candidates read **exactly** what A1u reads on all 18 §10.6 box cases (−4.4 … +4.6 %), to
the printed digit. Tangent fillets have no crease within reach, so the edge-aware estimate never
engages. Rule 2: pass.

### 12.4 The hook (seen case, `s15_hook_boxplace.md`)

Same 15 placements × 2 drivers as §11.5, mean [min … max] (std):

| reader | box, driver 0.5 | box, driver 0.25 | global 0.5 | global 0.25 |
|---|---|---|---|---|
| A1u | +5.0 [+0.9 … +11.1] (2.1) | +4.8 [+2.2 … +8.4] (2.0) | +1.3 [−2.5 … +8.8] (3.2) | +2.0 [+0.2 … +6.3] (1.9) |
| A1e | +1.6 [−0.4 … +5.9] (1.3) | +2.5 [+1.5 … +4.4] (0.9) | −1.1 [−3.5 … +1.1] (1.5) | +0.4 [−1.4 … +3.6] (1.6) |
| A1es | +0.6 [−1.5 … +5.9] (1.6) | +1.7 [+0.3 … +2.6] (0.6) | −1.5 [−4.1 … +0.9] (1.7) | +0.0 [−2.1 … +3.6] (1.8) |
| **A1eq** | **+1.1 [−0.9 … +5.9] (1.5)** | **+2.3 [+1.5 … +3.9] (0.7)** | **−1.6 [−4.1 … +0.9] (1.6)** | **+0.0 [−2.1 … +3.6] (1.8)** |
| shellS | −1.0 [−2.3 … +2.8] (1.3) | −1.0 [−1.7 … +0.4] (0.7) | +0.5 [−4.0 … +8.5] (3.3) | +0.8 [−2.4 … +5.5] (2.5) |
| painted | +0.1 [−3.0 … +5.9] (2.0) | +2.9 [−2.1 … +9.1] (2.6) | −5.7 [−10.7 … −0.2] (3.3) | −2.9 [−7.0 … +0.9] (2.2) |

The +5.9 maximum shared by A1e / A1es / A1eq (and box painted) is the 45° in-plane rotation at
driver 0.5, where the box field itself reads high. A side benefit on the **global** field: the
edge-aware estimate halves A1u's placement scatter on the hook (range 11.3 → 4.9 points at
h = 0.5), because the hot spot sits on a crease where the old patch was pinned at 2.5 cells.

![hook box, candidates, driver 0.5](stressbench-img/S15_hook_box_hc0.5.png)

### 12.5 Verdict by the pre-registered rule

Box results over all three families (18 shaft cases + 30 hook runs + 72 T12 runs):

| reader | worst under-read | worst over-read | rule 1 (≥ −5 %) | rule 2 (fillets ±0.5) | worst \|error\| |
|---|---|---|---|---|---|
| A1u | −4.4 | +19.3 | pass | — | 19.3 |
| A1e | −4.4 | +6.2 | pass | pass | 6.2 |
| A1es | −4.4 (T12 −4.3) | +5.9 | pass | pass | 5.9 |
| **A1eq** | −4.4 (T12 −2.6) | +5.9 | pass | pass | **5.9** |
| shellS (shipping surface mode) | **−11.9** | +19.1 | **fail** | — | 19.1 |

A1es and A1eq tie on worst |error| at the one hook placement where every reader is high. The
tiebreak is the programme's sign rule (under-prediction is the unsafe sign): A1es reads crease
vertices ≈ 3 % low wherever an edge carries a gradient, A1eq does not. **A1eq wins:** edge-aware
curvature, quadratic at creases. In the box it reads −4.4 … +5.9 % over 120 runs on three part
families. Its −4.4 is a fillet at 1 cell per radius in the driver (T8 r/d 0.05), and its +5.9 is a
field effect shared by every reader.

**Other finding — the probe refuses clicks on a grid-boundary face.** When a part extent is a whole
multiple of h, its max face lies on the grid's last node plane, a point on it indexes to cell n,
and `submodel::plan` returns `OutsideGrid` ("that point is not inside the analysis grid"). This
happened here on the T12 bar. In the app, a right-click on such a face (e.g. the hook's top face at
h = 0.5) would be refused the same way. The bench clamps the click 1e-9 h inside the grid (a no-op
for every interior click). The app is not changed.

**Amended Stage-2 recommendation (replaces §10.9 item 1 and §11.7's open question):** productionize
**A1eq as the §27 box reader**: A1u + the edge-aware curvature + the quadratic at creases, with the
crease detection from the working mesh's CAD-face normals. Show it as the probe card's headline in
place of the raw scored-cell max (+3 … +47 % on the hook). Gate it on all three families (shafts,
hook placements, T12) plus the existing smoke test. A1eq for the global display (the A1h question)
remains a separate decision: on fillets at 1–2 cells per radius no fitted reader sees the peak
(§10.5).

**STOP.** No production change and no §28 proposal until Stefan decides. (§13 tested this
recommendation on a held-out part: it fails the −5 % floor on a tight groove; see §13.6.)

## 13. Stefan's grooved shaft: Ansys case and A1eq's first held-out part (2026-10-05)

**Why:** Stefan's second Ansys study (`convergenceStudy.pdf`, `shaftWithGroove.step` in the repo
root, untracked like `roundbarwithstep.step` because `*.step` is gitignored).
It is the first part neither Stage 1 nor Stage 1.5 saw. It has a concave root like the shaft
fillets, sharp 90° convex edges half a groove radius away like the hook's creases, and a 0.5 mm
radius that is a single cell at the app's preview resolution. Bench-only (`groovecase.rs`,
`axiref::Groove`); raw tables in `stressbench-out/groove_ref.md`, `groove_ansys.md` and
`groove_place.md`.

### 13.1 Case

Ø12 × 50 mm shaft along x. A semicircular groove of radius 0.5 mm is centred on the surface at
x = 25 (root Ø11). The part has five CAD faces; the torus is entity 55. Material: solid steel,
E = 200 GPa, ν = 0.3. Fixed Support on the x = 0 face (entity 54). Three separate load cases on
the x = 50 face (entity 56):

* LC1: 100 N transverse +Y (bending, M = 2500 N·mm at the groove);
* LC2: −100 MPa pressure (a 100 MPa pull, 11 309.7 N);
* LC3: 5000 N·mm torque about x (Ansys "Moment", deformable).

The voxel model binds the BCs by STEP entity id exactly as the app does. The torque is the app's
`Moment` BC. Scored: max von Mises (σ₁ alongside) over the groove torus.

### 13.2 Pre-registered before any voxel run

* **Reference:** the in-house axisymmetric-harmonic Q9 ladder on a new 14-block exact-arc groove
  mesh, not either Ansys mesh (the two disagree by 1.6–4 %).
* **A1eq is frozen** as committed in `a4f9781`: 20° crease threshold, quadratic at creases, A1u
  defaults.
* **Pass rule for the §12 recommendation:** in the §27 box, A1eq reads within −5 … +6 % of the
  reference for every load case and placement, at drivers 0.5 and 0.25. The box is at 4 / 8
  cells per groove radius at those drivers.

### 13.3 Reference, and which Ansys mesh is closer

The ladder runs to 47 616 Q9 elements (573 k DOF), giving GCI ≤ 0.007 % on every load case
(`ref-validate` unchanged).

| load case | ref von Mises | Ansys hex 2 mm | Ansys tet 1.5 / 0.2 mm | ref σ₁ | hex | tet | Kt (σ₁, net) |
|---|---|---|---|---|---|---|---|
| LC1 bending | **41.867** | 42.626 (+1.8 %) | 40.978 (−2.1 %) | **46.056** | 56.021 (+21.6 %) | 45.487 (−1.2 %) | 2.407 |
| LC2 tension | **288.954** | 293.85 (+1.7 %) | 289.06 (**+0.04 %**) | **317.936** | 326.5 (+2.7 %) | 319.72 (+0.6 %) | 2.672 |
| LC3 torsion | **55.993** | 57.608 (+2.9 %) | 56.141 (**+0.3 %**) | **32.327** | 33.26 (+2.9 %) | 32.423 (+0.3 %) | 1.690 |

* **Stefan's tet mesh is converged for tension and torsion** (within 0.3 %). In bending both
  Ansys meshes are about 2 % off, in opposite directions.
* **The hex mesh's LC1 σ₁ of 56.0 is not the groove.** At the groove root σ₁/vM = 1.10 (the reference
  in LC1 and LC2, and both Ansys meshes in LC2), so 56.0/42.6 = 1.31 cannot be the root. It is the triaxial corner of the fixed
  face, a support singularity.
* The voxel model's stiffness matches the reference within ±0.5 % at every h ≤ 0.35 (displacement
  probes 5 mm inboard of the loaded face). The `Moment` BC loads the shaft as the reference does.

### 13.4 Ladder at the app grid (global field)

Peak von Mises error, % (cells per groove radius in brackets). Full tables with σ₁, hot-spot
locations and the remaining readers are in `groove_ansys.md`.

| h (c/r) | LC1 painted | LC1 shell | LC1 A1eq | LC2 painted | LC2 shell | LC2 A1eq | LC3 painted | LC3 shell | LC3 A1eq |
|---|---|---|---|---|---|---|---|---|---|
| 0.5 (1) | −53.3 | −39.4 | −61.6 | −49.4 | −39.9 | −59.8 | −34.9 | −19.7 | −38.0 |
| 0.35 (1.4) | −42.0 | −33.5 | −61.2 | −41.9 | −33.0 | −60.4 | −27.2 | −12.5 | −32.8 |
| 0.25 (2) | −35.0 | −23.3 | −39.6 | −29.6 | −23.6 | −39.0 | −14.1 | −3.9 | −17.7 |
| 0.18 (2.8) | −27.7 | −14.7 | −14.9 | −20.4 | −15.7 | −14.8 | −10.4 | −1.2 | −5.5 |
| 0.125 (4) | −19.9 | −13.0 | −3.4 | −17.0 | −13.8 | −3.0 | −8.1 | −1.0 | −1.6 |

**A 0.5 mm groove is not in the print-resolution field.** The default display reads −35 … −53 %
in bending and tension at h = 0.5 … 0.25, and still −20 % at 4 cells per radius. The whole
circumference reads low, not just the hot spot (`GR_LC1_h0.25.png`). Raw cell values scatter
−19 … +13 % from h = 0.35 down. The global ladders are pre-asymptotic, so Richardson is not
quoted.

![groove LC1 global h=0.25](stressbench-img/GR_LC1_h0.25.png)

### 13.5 The §27 box over 15 placements per driver (90 box runs)

The placements are the 8 sub-cell offsets plus 7 rotations, including 10 / 22.5 / 45° about the
shaft axis, axis tilts of 10 / 30° (z) and 45° (y), and 37° oblique. Each box is clicked at that
placement's own painted max. **Coverage:** the reference maximum over the angles each box's scored
patch covers is within 0.1 % of the true peak in all 90 runs. Every box contains the peak, so
every error below is the reader's.

Peak von Mises error in the box, mean [min … max] %:

| reader | LC1, driver 0.5 | LC2, 0.5 | LC3, 0.5 | LC1, driver 0.25 | LC2, 0.25 | LC3, 0.25 |
|---|---|---|---|---|---|---|
| cells (probe card headline) | +3.5 [−1.1 … +11.0] | +8.5 [+2.2 … +24.9] | +1.5 [−0.6 … +6.6] | +15.5 [+9.6 … +21.4] | +15.9 [+13.3 … +22.4] | +6.4 [+2.9 … +12.5] |
| painted | −21.0 [−23.8 … −18.5] | −17.2 [−19.9 … −14.7] | −9.2 [−11.5 … −8.0] | −10.4 [−14.5 … −5.6] | −6.8 [−11.4 … −4.3] | −2.6 [−5.0 … −1.4] |
| shell | −15.0 [−20.1 … −11.5] | −12.7 [−19.3 … −6.1] | −1.6 [−4.1 … +0.1] | −9.2 [−11.6 … −6.6] | −10.3 [−11.9 … −7.3] | −2.2 [−3.2 … −0.3] |
| shellS | −22.5 [−26.6 … −20.0] | −20.6 [−25.1 … −17.5] | −7.1 [−10.0 … −6.1] | −16.7 [−18.8 … −15.3] | −17.0 [−18.2 … −14.7] | −6.2 [−6.4 … −5.4] |
| **A1eq** (= A1u here) | **−6.0 [−9.8 … −3.5]** | −3.4 [−6.2 … −0.2] | −2.2 [−4.5 … −1.3] | **−1.7 [−6.1 … +0.8]** | −1.6 [−3.9 … +0.8] | +0.5 [−1.3 … +1.2] |

* **A1eq is the only box reader near the reference on a tight notch.** The shell readers, which
  were best on the gently curved hook, read 6–27 % low here. In this concave groove the CST
  layer sits on a stress gradient that falls steeply into the root.
* **A1eq reads exactly what A1u reads.** The peak is at the root, a true 0.5 mm radius and not a
  crease, so the crease rule never engages. The A1eq-vs-A1u question from §12 does not arise.
* **What fails is resolution.** At 4 cells per radius (driver 0.5) A1eq traces the root about 5 %
  below the reference with a few % of ripple, and its printed peak lands −0.2 … −9.8 %
  (`GR_LC2_box_hc0.5.png`). At 8 cells per radius (driver 0.25) it is within −3.1 … +1.2 % on 43
  of 45 runs. The two misses are both bending, at orientations that put the peak diagonal to the
  grid: −6.1 % with the bending plane 22.5° off the grid axes, and −5.5 % with the axis tilted
  10°.
* **The probe card's raw-cell headline never reads more than 1.1 % low,** but reads up to +25 % high.

![groove LC2 box driver 0.5](stressbench-img/GR_LC2_box_hc0.5.png)

![groove LC1 box driver 0.25](stressbench-img/GR_LC1_box_hc0.25.png)

### 13.6 Verdict by the pre-registered rule

**A1eq fails the rule on this part:**

* bending at both drivers (−9.8 % at 0.5, −6.1 % at 0.25);
* tension at driver 0.5 (−6.2 %).

Torsion passes at both drivers, and tension at 0.25. Over all four families (shafts 18, hook 30,
T12 72, groove 90 = 210 box runs) A1eq's worst under-read is −9.8 % (groove, 4 box cells per
radius). On the groove at 8 box cells per radius it is −6.1 %.

The failure is A1u's known shortfall below about 10 cells per radius on a concave radius (§10:
"−4 … −9 % at 5 c/r, ±2 % at 10").

* **At the app's own grid the groove box passes,** like the shafts did: −4.3 / −0.3 / −1.7 % at
  driver 0.5 and −0.5 / −1.7 / +1.0 % at 0.25.
* **The §10.6 shaft boxes were one placement per case.** Their worst, −4.4 %, was T8 r/d 0.05 at
  5 box cells per radius, a notch of similar severity (Kt 2.69 tension, 2.27 bending). This
  part's placement arm adds 2–5 points of low-side scatter at 4–8 c/r, and that is what crosses
  −5 %.

Nothing in the crease rule caused it, and nothing in the crease rule can fix it.

**What this means for Stage 2 (for Stefan's decision; nothing is tuned here):** A1eq stays the best
box reader on every family. The shell readers fail tight notches, the hook rules out painted, and
the raw headline is unbounded on the high side. But "A1eq in a refine-4 box" does not meet the
−5 % floor once the feature radius is under about 8 box cells. Two ways forward, each needing its
own pre-registered test:

1. **Resolution-gated A1eq:** the probe keeps refining (a second level, or refine 8) until A1u's
   own curvature estimate shows at least N box cells per radius at the hot spot, with N fixed
   before the test (§10's data suggests 10). It is cheap: the groove box at driver 0.25 is 0.26 M
   cells and under 2 s; one more doubling is about 2 M.
2. **B5, Q2 elements in the box:** the report's original next item. It attacks the element-order
   deficit directly instead of out-refining it.

**STOP.** No production change and no §28 proposal until Stefan decides. (§14 evaluates both
options for feasibility.)

## 14. Stage-2 feasibility: deeper boxes vs Q2 in the box (2026-10-05)

**Why:** §13.6 left two ways forward, and Stefan asked for both to be evaluated for feasibility.

* **Option 1, resolution-gated A1eq,** is measured here with the shipping `submodel::refine` and
  nothing else (`groovecase::stage2_feasibility`; `s2_groove.md`, `s2_groove_n5.md`,
  `s2_tess_*.md`).
* **Option 2, B5,** is assessed from the bench's existing Q2 prototype (E0.7, `fem3d.rs`) and the
  research notes.

**The groove is a SEEN part for every number in this section.** Any gate threshold taken from it
must be pre-registered and validated on new parts before it ships.

### 14.1 Option 1: variants and the gate signal

All variants use A1eq, read the same 15 placements × 3 load cases × 2 drivers as §13.5, and are
clicked at each placement's painted max:

| variant | what | cells | native box s |
|---|---|---|---|
| r4 | today: refine 4, ±8 driver cells | 0.21–0.31 M | 0.7–1.4 |
| r8 | refine 8, same extent | 1.7–2.5 M | 3.0–4.6 |
| r8s | refine 8, ±4 driver cells (today's cell count) | 0.31–0.37 M | 0.6–0.9 |
| nest | r4, then a second r4 box (±8 of its own cells) driven by the first, clicked at its A1eq peak | 0.50–0.63 M | 1.9–2.8 |

Wasm, single-threaded, scaled from §5's 17–19 s for a 0.3 M-cell box (≈ 60 µs per cell), the box
solve alone takes roughly: r4 15 s, r8s 20 s, nest 35 s, r8 2 min. The A1eq read adds ≈ 1–4 s
(§10.7).

**The gate signal works.** A1eq's own edge-aware curvature estimate at the r4 hot spot reads 4.0
box cells at driver 0.5 and 7.9–8.0 at driver 0.25, in all 90 runs: the 0.5 mm radius exactly. On
the hook it reads 89–161 box cells (ρ ≈ 10 mm, `s2_gate_hook.md`), because the chamfer creases are
ignored as designed. It is infinite on the T12 bars' flat faces, and on the shaft fillets it is
r_f / h_box (T7 8 / 16, T8 5 / 10 / 20). A gate at N ≈ 8–10 cells per radius would therefore leave
the hook, T12 and most shaft cases bit-identical, and fire on the groove at driver 0.5 and on T8
r/d 0.05.

### 14.2 Results: the tessellation is the second limit

A1eq peak error in the box, worst under-read … worst over-read (%) over 15 placements:

**App tessellation** (meshStep auto, 15° normal deviation: 45 k triangles, ≈ 0.13 mm facets across
the groove):

| driver | r4 | r8 | r8s | nest |
|---|---|---|---|---|
| 0.5 (LC1 / LC2 / LC3) | −9.8 … −0.2 | −5.9 … +3.7 | −11.8 … +3.5 | −0.8 … **+8.0** |
| 0.25 | −6.1 … +1.2 | **−0.4 … +5.0** | −3.8 … +4.0 | +5.4 … **+11.5** |

**5° tessellation** (same STEP, `normalDeviation 5`, surfaceDeviation 0.001, maxEdge 0.25:
304 k triangles, ≈ 0.04 mm facets):

| driver | r4 | r8 | r8s | nest |
|---|---|---|---|---|
| 0.5 — LC1 | −9.2 … −1.4 | −4.0 … +0.9 | −7.7 … −0.7 | **−3.1 … +1.0** |
| 0.5 — LC2 | −4.6 … −0.3 | −0.3 … +2.9 | −3.4 … +1.1 | −2.0 … +2.6 |
| 0.5 — LC3 | −3.2 … +0.3 | −1.0 … +2.1 | −3.6 … +1.0 | −1.7 … +1.3 |
| 0.25 — LC1 | **−3.9 … +0.2** | −2.2 … +1.9 | −5.4 … −1.7 | −1.8 … +0.9 |
| 0.25 — LC2 | −1.9 … +1.7 | −1.1 … +1.8 | −3.8 … +0.2 | −1.2 … +9.6 ⚠ |
| 0.25 — LC3 | −0.3 … +1.8 | 0.0 … +2.5 | −1.0 … +1.8 | −0.5 … +0.9 |

The ⚠ is the one nested box that reached the first box's artificial cut face. The nested solve
then treats that cut as a real boundary. It is a nesting geometry artefact; a product would keep
the second box at least one cell inside the first box's cuts. A 2° tessellation (1.1 M triangles)
reads like the 5° one on the two placements tried (`s2_tess_groove_n2.md`).

* **At 4 box cells per radius the limit is resolution:** about −7 … −9 % in bending whatever the
  facets.
* **From 8 box cells per radius on, the limit is the tessellation.** With the app's facets (about
  two box cells long at 8 c/r), today's box reads −6.1 % at driver 0.25, and the nested boxes read
  the faceted groove at +5 … +12 %. With 5° facets the same boxes read −3.9 … +2.9 %. Rule of
  thumb from these runs: the scored face's facets must be no longer than about one box cell, i.e.
  a normal deviation of at most h_box / ρ radians (about 7° at 8 c/r, 3.6° at 16 c/r).
* **Passing the −5 … +6 % rule on all 45 runs per driver (5° facets):** r8 at both drivers;
  nest at driver 0.5 (−3.1 … +2.6, at 2.2× today's cells); r4 at driver 0.25. r8s fails at both
  drivers (to −7.7 %): a ±4-cell box around a one-cell notch takes its boundary displacements
  from a field that is still wrong there.

### 14.3 Option 2: B5, Q2 elements in the box

* **What exists:** the bench already has a voxel Q2 solver (`fem3d.rs`: HEX20 / HEX27 on the
  production lattice, exact cut-cell quadrature, and a two-level p-multigrid onto the Q1 corner
  mesh), so the element itself is not the open question.
* **What was measured (E0.7, §3.6):** on the Kirsch bore at 5 cells per radius, Q2 with ersatz or
  unstabilised exact-cut cells reads WORSE than Q1 read at the surface (HEX20 −6.1 %, HEX27
  −17.8 %, against HEX8 +3.4 %). At equal DOF (2.5 c/r) it reads +3.5 … +8.6 %. Small cut cells
  wreck p = 2 without stabilisation.
* **What is missing:** cut-cell stabilisation, either a ghost penalty (jumps of the first and
  second normal derivatives on the faces of cut cells) or cell aggregation (AgFEM: the DOFs of
  badly cut cells constrained to extend an interior neighbour). The literature proves both
  restore optimal convergence and conditioning, with multigrid available (immersed note
  KQ3/KQ5). It publishes **no peak-stress / Kt accuracy at p = 2**.
* **What it does not fix:** exact cut quadrature integrates over the tessellated surface, so B5
  has the same facet requirement as option 1. Q2 resolves facet kinks better, so arguably a
  stricter one.
* **What it could save:** B5's promise is "Q2 at h/2 ≈ Q1 at h/4 in DOF, with higher-order
  accuracy". Option 1's measured premium is 2.2× cells (nest) to 8× (r8) on a box that solves in
  about 1 s native. B5 can therefore save at most a few seconds native, about 20 s – 2 min in wasm,
  per probe.
* **Effort:**
  * entry experiment: AgFEM-stabilised Q2 in `fem3d` on T2 and the groove box, about a week,
    outcome uncertain;
  * production: matrix-free Q2 kernel, per-cut-cell matrices, stabilisation terms, p-MG onto
    the box's HEX8 hierarchy, Q2 boundary sampling, wasm memory and a Q2-aware reader; about
    4–8 weeks.

### 14.4 Verdict

| | option 1: gated deeper box | option 2: B5 |
|---|---|---|
| accuracy on the groove (measured) | passes −5 … +6 % on all 90 runs, given fine facets | unmeasured; the unstabilised version (E0.7) loses to Q1 |
| depends on fine tessellation | yes | yes |
| new numerics | none (shipping `submodel::refine`, refine 4/8, any driver) | stabilised Q2 cut cells, p-MG, new kernel |
| runtime cost when it fires | +1.2× (nest) … +7× (r8) box cells | ≈ today's box, if it works |
| effort | ≈ 3–4 weeks incl. validation | ≈ 1 week to learn whether it can work, then 4–8 weeks |
| risk | low: the remaining pieces are plumbing | high: no published p = 2 Kt evidence, negative E0.7 |

**Option 1 is feasible and is the recommendation; option 2 is feasible only as research and buys
little at box scale.** The work for option 1:

1. Port A1eq into `filasim-core` (the Stage-2 plan already), with the context build restricted to
   the patch.
2. Gate: the probe solves today's box. If A1eq's curvature at its peak is under N box cells
   (pre-register N; this part suggests 8, and 10 gives margin), a second refine-4 box nests at
   that peak, kept at least one cell inside the first box's cut faces. The card states the cells
   per radius it reached.
3. Tessellation: re-tessellate the scored CAD face for the box with facets no longer than the
   final box cell. This needs a per-face option in meshStep, which today has only global
   settings. For STL imports there is no exact surface; the card should say the result reflects
   the facets.
4. Validate with a pre-registered gate test on the shafts, hook, T12, the groove and at least one
   new held-out part, plus the smoke test and regbench.

**STOP.** Bench-only; no production change and no §28 proposal until Stefan decides.

## 15. Stage 2: the §28 deep probe, built and validated (2026-10-05)

**Why:** Stefan chose option 1 of §14: a resolution-gated deeper box. DESIGN §28 records the proposal and
pre-registers the validation (§28.3) before anything was run. This section reports that validation,
run through the production entry point, plus the checks that came before it.

### 15.1 What shipped, and what is dormant

| piece | where | state |
|---|---|---|
| A1eq reader | `filasim-core/src/surfrecover.rs` | port of the bench reader frozen at `a4f9781`; context built from the box region only |
| gate + nested box | `filasim-core/src/deepprobe.rs` | first box → A1eq (coarse pass) → gate ρ < 10 box cells → nested refine-4 box (±8 first-box cells, ≥ 3 cells inside the first box's cuts) → A1eq (full pass in the hot zone) |
| per-face re-tessellation | meshStep `faceOverrides` (branch `face-overrides`, 0.1.2) | built and tested in meshStep; **not published**. The app pins 0.1.1 from npm and feature-detects, so in the shipped app the box reads the imported facets and the card says so until 0.1.2 is published and the pin moved |
| wasm / worker / store / card | `filasim-wasm`, `web/src` | Solid + Voxel probes take the deep path; As-printed and the shell modes are unchanged |
| grid-boundary click | `submodel::plan` | the §12.5 `OutsideGrid` refusal is fixed |

### 15.2 Checks before validation

* **Port fidelity** (`stressbench port`, `port_*.md`): the core port against the bench reader on the same
  solves and meshes, 402 pairs (shafts 18, hook 60, T12 144, groove 180). The largest printed
  difference is 0.0 points. Pre-registered limit: 0.1.
* **Contract tests** (`tests/deepprobe.rs`, smoke-wasm §28 block): on a 0.5 mm groove the gate reads
  4.00 box cells and fires, and the nested box resolves 16.0 cells with driver slip 1e-5. On a flat
  bar the gate stays off and A1eq reads within 2 % of beam theory. `deep: false` and As-printed results
  keep the §27 reading. The drawn A1eq maximum equals the headline.
* **Shipping-path guards:** `regbench --check` gives +0.000 % on all 91 quality metrics against a
  baseline saved at the pre-change commit `d0a8a1d`; `node scripts/preflight.mjs` passes every hard gate.
* **Cost** (dec. 3/4 amendment, made before validation): a full A1eq read of a re-tessellated box took
  325 s in single-threaded wasm. Reading only the hot zone, with a coarse pass for the gate, takes
  28.6 s, and the reading is unchanged to the digit.
* **STEP end to end** (`scripts/stressbench/deep-step-check.mjs`): Stefan's groove, 100 MPa pull,
  h 0.5, one placement, through the app's converter, the wasm bundle and meshStep 0.1.2.
  * Imported 15° facets: +8.0 %.
  * Re-tessellated (3 faces, 401 k triangles, 1.0 s): +3.0 %.

  One placement is not evidence; the validation below is.

### 15.3 Validation by the pre-registered rule (`stressbench s28`, `s28_*.md`)

Every run goes through the production `deepprobe::deep_probe`. For each run:

* **Global solve:** on the app tessellation.
* **Box surface:** the working mesh, or meshStep's re-tessellation of the faces the production
  `retess_request` asks for, placed like the part.
* **Loads and supports:** carried over by the production `map_bcs_by_face`.
* **Click:** the placement's painted max. The shafts are clicked at the reference peak, as in §10.6.
* **Box:** default tier (refine 4, ±8), gate at 10 box cells per radius.

Raw tables are in `s28_seen.md` and `s28_unotch.md`. `peak on feature` checks that the headline
corner lies on the family's scored faces; it held on all 300 runs.

**Seen families: 210 runs, all within −5 … +6 %.**

| family | runs | worst under | worst over | gate fired |
|---|---|---|---|---|
| shaft fillets (T7real, T7syn, T8 ×3; σ₁) | 18 | −0.8 | +5.0 | 8 (T7 at driver 0.5: 8.0 box cells per radius; T8 r 0.5) |
| hook (von Mises vs Ansys, 15 placements × 0.5 / 0.25) | 30 | −0.7 | +4.8 | 0 (ρ ≈ 10 mm) |
| T12 bars (σ₁ exact, 72 runs) | 72 | −2.6 | +5.5 | 0 (flat faces) |
| groove (von Mises, 15 × 2 drivers × 3 LCs) | 90 | −3.3 | +3.1 | 90 (4.0 / 8.0 → 16 / 32 box cells per radius) |

For the groove, §13.5 measured today's r4 box with A1eq at −9.8 … +1.2 % on the app facets. The deep
probe with re-tessellation reads −3.3 … +3.1 %. The worst over-read of the seen families (+5.5 %) is
a T12 sharp edge, where the gate does not fire; §12.2's single-box A1eq read +4.2 % there.

**Held-out U-notched shaft: 90 runs; driver 0.25 passes, driver 0.5 FAILS.** The reference is the
axisymmetric ladder (`s28_unotch_ref.md`, GCI ≤ 0.005 %). Von Mises / σ₁: LC1 bending
41.80 / 46.86 MPa, LC2 tension 616.9 / 691.8, LC3 torsion 55.22 / 31.88. Kt(σ₁, net Ø12) is 3.18 /
3.89 / 2.16.

| load case | driver 0.25 (6.4 → 25.6 box cells per radius) | driver 0.5 (3.2 → 12.8) |
|---|---|---|
| LC1 bending | −3.5 … +0.1, pass | −48.9 … −3.3, **13 of 15 fail** |
| LC2 tension | −3.7 … +1.0, pass | −29.3 … +4.9, **9 of 15 fail** |
| LC3 torsion | −1.6 … +0.6, pass | −43.5 … −3.4, **9 of 15 fail** |

The gate fired on all 90 runs and the nested box always reached ≥ 12.8 of its own cells per radius,
so by its own signal every reading was "resolved".

### 15.4 Why driver 0.5 fails: the global model bridges the notch (`s28diag`, `s28_unotch_diag.md`)

LC2, driver 0.5, all 15 placements. The **gap** is the notch's empty slot, x ∈ 25 ± 0.4,
r ∈ (6.4, 8). It is 0.8 mm wide, which is 1.6 global cells.

| placement | gap cells kept solid | u_x error, 5 mm from the load | deep probe | cut-face first / nested | today's §27 card (raw cells) | bridged faces (exploration) |
|---|---|---|---|---|---|---|
| off000, offy50, offz50, rx10, rx22, rx45 | **all** (occ 0.32) | **−6.0 … −6.1 %** | **−25.9 … −28.4 %** | 8.0–9.3 % / 2.4–2.7 % | −17.9 … −22.9 % | 71–86 |
| rz30, robl | 34–38 % | −3.2 / −3.3 % | **−13.4 / −17.2 %** | 6.3 / 6.5 % | −5.2 / −5.6 % | 0 |
| rz10 | 39 % | −1.3 % | −6.1 % | 3.2 % | +1.3 % | 0 |
| off252525, off755025, off126337 | half | −0.6 … +1.1 % | −1.4 … +3.6 % | 2.8–3.6 % | +9.5 … +10.8 % | 0 |
| offx50, off505050, ry45 | **none** | −0.4 … +0.7 % | −0.9 … +5.4 % | 1.8–3.7 % | +8.3 … +18.1 % | 0 |

* **The mechanism.** At most placements the 0.5 mm grid straddles the 0.8 mm slot with two cells
  that are each 32 % occupied. That is above the solid floor, so they are kept as soft ersatz
  material ACROSS the gap. The global model is then about 6 % too stiff and carries load across the
  notch. The box resolves the slot (4 box cells), but it is driven on its cut faces by that
  bridged field, so the notch root reads low. Where a cell boundary falls so that the middle cell
  is empty (offx50, off505050, ry45), the global model is right within 0.7 % and the probe passes.
  At driver 0.25 the slot is 3.2 cells wide, never bridged, and every run passes.
* **The reader is not the cause.** The reader, the gate and the nested box behave as designed:
  ρ reads 6.40 / 25.6 box cells, exactly the 0.4 mm root, and the driver slip is ≤ 5e-5. A box
  cannot correct a driver that has lost the feature.
* **The failure is silent.** The cut-face agreement reads 8–9 % on the bridged boxes against 2–4 % on
  the good ones. Both are under the shipped 15 % limit (§27 dec. 14), so the card would show "Box too
  small" on none of them.
* **Today's §27 card fails the same way.** Its raw-cell headline reads −18 … −23 % on the bridged
  placements, 4–8 points less wrong than the deep probe. Its +8 … +18 % over-read elsewhere partly
  offsets the driver error, and the deep probe has no such over-read. On this failure mode §28 is
  therefore WORSE than the status quo, while it is better on every other measured case.
* **Exploration only — not pre-registered, not shipped.** The `bridged faces` column counts pairs of
  face-adjacent solid global cells inside the box whose shared face has no material in the box's fine
  grid on either side. It finds every axis-aligned bridge (71–86 faces) and none on the passing
  placements. It misses the three tilted bridges (rz10 / rz30 / robl), where the slot crosses
  the cells diagonally. It is evidence that a detector is feasible, not one.

### 15.5 Verdict and STOP

By the pre-registered rule (§28.3) **the deep probe fails its held-out part** (31 of 90 runs outside
−5 … +6 %, all at driver 0.5). Nothing was tuned against it. What the evidence says:

1. Where the global model contains the feature, the deep probe meets the rule everywhere tried: 210
   seen runs, the held-out part at driver 0.25, and the held-out placements at 0.5 where the slot is
   not bridged.
2. The failure is a **driver-fidelity limit shared with the shipping §27 box**: a gap narrower than
   about 2 global cells is bridged in the global voxel model. The shipped cut-face check does not
   see it, and the deep probe reads it 4–12 points lower than today's card.

Options for Stefan. None is implemented, and each would need its own pre-registered test on a NEW
held-out part, because the U-notch is now seen:

* **(a) Refuse or flag bridged gaps.** A geometric check on the box's own fine grid against the
  global, completing the exploratory detector so it handles diagonal bridges, or a pre-solve
  thin-gap check on the CAD surface (opposite-facing surfaces closer than 2 global cells). The card
  would lead with "the analysis grid bridges a gap here; refine the global resolution".
* **(b) Gate the probe on the driver.** Run the deep probe only where the global model resolves the
  feature's neighbourhood (gap and wall ≥ 2–3 global cells), and otherwise show today's §27 reading
  with the warning.
* **(c) Keep the deep probe off by default.** Leave it behind `deep: true` until (a) or (b) is validated.

**STOP.** The §28 code is committed on this branch only. master is untouched and nothing is pushed.
meshStep 0.1.2 is unpublished.

## 16. The thin-gap flag (DESIGN §28.6), validated on a new held-out part (2026-10-06)

**Why:** this is Stefan's decision on §15.5. Bridging sub-cell gaps is wanted, because it is how an
assembly analyzes as one part. So a gap the analysis grid cannot resolve is **flagged, not fixed**.
DESIGN §28.6 records the flag, and §28.7 pre-registered its test (commit `619d46b`) before any of
it ran.

### 16.1 What was built

| piece | where |
|---|---|
| the scan (dec. 14–17) | `filasim-core/src/thingap.rs`; `WindingBvh::first_hit` (segment query, two-sided Möller–Trumbore) |
| result notice + log (dec. 19) | wasm `gap_report()`, `store.reportThinGaps` after every solve and optimize |
| card (dec. 18) | every refine report carries `gap` (the scan summed over the first box). A flagged card leads with "Likely reads low …, set the voxel size to w/3 or less", greys the number, and drops the cells-per-radius line |
| band (dec. 7, released by §16.3) | shown only on unflagged, resolved deep-probe cards whose cut faces agree, read on re-tessellated faces (or facets already finer than the box) |

* **Sampling, an implementation change made before any held-out run:** rows along the
  triangle's two short edges at ≤ h, each row split at ≤ h. This replaces the k² sub-triangles
  of dec. 14, which would have put 2,500 samples on one 24.6 × 0.2 mm sliver facet. The spacing
  is the same (≤ h).
* **Guards:**
  * `regbench --check` gives +0.000 % on all 91 quality metrics against `619d46b`, and preflight
    is green.
  * smoke-wasm (509 ok) gains a §28.6 block, which checks five things:
    * a 0.8 mm slot is flagged at 0.5 mm voxels (1.60 cells across, 47.7 mm² of wall), in the
      report and on a card in the slot;
    * a box away from the slot is not flagged;
    * the slot gives 0 sites at 0.25 mm;
    * a round groove gives 0 sites;
    * a 0.4 mm gap between two bodies is information only.
  * 8 unit tests:
    * a slot, a small hole, two bodies;
    * a round groove and a fillet (no sites);
    * the U-notch, flagged at 1.6 cells and not at 3.2;
    * facet orientation;
    * bridging read from the grid.
* **Cost:**
  * 0.02–0.03 s per V-notch run (native, 16 threads);
  * 67 ms single-threaded wasm on the smoke test's slotted bar (1,403 sites);
  * 0.19 s for the bodies check (37 k triangles).

### 16.2 Reference work (`s28_vnotch_ref.md`)

* **The tilted-flank mesher at 0°** reproduces the U-notch reference to the printed digit:
  * von Mises 41.818 / 616.889 / 55.219 MPa;
  * σ₁ 46.867 / 691.827 / 31.881 MPa.
* **The V-notch STEP** goes through meshStep closed: 19,488 triangles, 7 faces, volume −0.126 % against
  the exact solid of revolution (15° facets). At 0° the generator's output is byte-identical to
  the U-notch file.
* **Reference, levels 0–3,** von Mises:
  * LC1: 25.887 MPa (GCI 0.024 %);
  * LC2: 705.387 MPa (GCI 0.001 %);
  * LC3: 34.355 MPa (GCI 0.001 %).

  A level-4 run was abandoned (7 GB, > 40 min). The harness computes its reference from levels
  0–3, as it did for the U-notch.

### 16.3 Held-out V-notched shaft: PASS (`s28_vnotch.md`)

Ø20 × 50, V-notch at x = 25: depth 3, root r 0.5, flanks 10° off radial. The gap is 0.98 mm across
at the root tangents and 1.90 mm at the mouth. 15 placements × 2 drivers × 3 load cases, von Mises
against §16.2.

| driver | flagged | error range | outside −5 … +6 |
|---|---|---|---|
| 0.5 (root gap 2.0 cells) | **45 of 45**: 2.1 cells across the narrowest flagged gap, 29–46 mm² of wall in the first box, all "open" (the grid fills less than half of it) | −5.6 … +0.4 | 2, both flagged (LC2 off505050 −5.6, LC1 robl −5.4) |
| 0.3 (3.3 cells) | **0 of 45** | −3.6 … +0.8 | 0 |

* **Rule 1:** 45 unflagged runs (≥ 30, so conclusive), none outside −5 … +6 %. **Pass.**
* **Rule 2:** the pin in the bore gives 779.1 mm² between bodies and 0 in a body. **Pass.**

What it shows:

1. **The flags fell exactly where the geometry said they would,** at every placement and rotation.
2. **The flag is conservative on this part.** 43 of the 45 flagged runs would have passed. A V that opens
   at 20° is not bridged: every flagged site reads open, and the driver stays close. On the
   U-notch, the same 1.6–2 cells meant −49 %. The flag does not try to tell these apart. Below 3
   cells it says "not resolved here", which is true of both.
3. **The deep probe's claim with the flag:** within −5 … +6 % on every run the flag leaves
   unflagged. That covers 45 new held-out runs, plus the seen families' runs (§16.4).

### 16.4 The flag on the seen families (`s28_flags_seen.md`, reported, not graded)

`s28` was re-run on every seen family with the flag column: 300 runs in 3976 s. The probe readings are
the same as §15 to the printed digit.

| family | runs | flagged | unflagged outside −5 … +6 |
|---|---|---|---|
| shaft fillets, hook, T12, groove | 210 | **0**, so no false positive on any seen part | 0 |
| U-notch, driver 0.25 (3.2 cells) | 45 | 0 | 0 |
| U-notch, driver 0.5 (1.6 cells) | 45 | **45**: all 31 failures of §15 are among them | — |

**Across both tests, 300 runs are unflagged: 210 seen, 45 U-notch at 0.25 and 45 V-notch at 0.3.
None reads outside −5 … +6 %.** Every run that failed the band (31 on the U-notch, 2 on the
V-notch) was flagged.

## 17. The surface shell on STL imports (DESIGN §29): no quality gate exists (2026-10-07)

**Why:** the §27.6 surface shell reads at print resolution 2–3× closer than the painted field, but
it is gated to STEP imports because the tessellation IS its element mesh. DESIGN §29 asked whether
an STL can be **conditioned** into an acceptable element mesh and a **measured quality gate**
(Q1–Q5) put in place of "STEP only". The plan was pre-registered (`7839f56`) and amended before any
run (`84c9aa1`). The gate was fitted on the seen set and frozen (`17d2889`) before the held-out run.
Tables: `stressbench-out/s29_seen.md` (stage A), `s29_seen_decomp.md` (stage A plus the
exploratory decomposition) and `s29_held.md` (stage B).

### 17.1 What was built

| piece | where |
|---|---|
| dec. 3 conditioning: longest-edge bisection, aspect 2.5, target h, floor h/4 | `surfshell::condition` (exactly `capped_edges`) |
| dec. 9 sliced conditioning (reported arm) | `surfshell::condition_sliced` |
| Q1–Q5 over a region, adjacency from the whole mesh | `surfshell::mesh_quality`, `mesh_quality_in` |
| the benchmark | `stressbench s29 --stage A` or `--stage B` (`s29.rs`) |

* **Found before any run:** dec. 3 cannot remove slivers. Bisection never improves a triangle's
  smallest angle, so a needle keeps its apex angle and a diagonal-split strip reproduces itself:
  * a 60 × 1.3 mm strip at h 0.5 ends at median aspect 5.1, with 11 % of its elements above
    `MAX_ASPECT` (`bisection_keeps_the_smallest_angle`);
  * Stefan's decision: keep dec. 3 graded and add the sliced arm, reported only;
  * on the same strip, the sliced arm gives median aspect 1.76 with 99.9 % of the area at aspect ≤ 3
    (`slicing_removes_slivers`);
  * both conditioners tile 3 000 random facets exactly (area, plane, winding).
* **Guards:**
  * 150 core lib tests pass.
  * `regbench --check` gives +0.000 % on all 91 quality metrics against a baseline saved at
    `7839f56`.
  * The committed `regbench-baseline.tsv` predates later optimizer changes and reads up to ±0.33 %
    on HEAD itself, with or without this work.

### 17.2 Stage A: the seen set, and the gate it fits (DESIGN §29.3)

* **Parts:** the round cantilever, T7, T8 r 0.5 / 1 / 2, the groove and the hook.
* **Runs:** h 0.5 and 0.25 at the app grid; variants S5 / S15 / S30 / SC; readers chip / chipS / card.
  That is 330 graded readings per arm.
* **Pass:** the max and the 99.9th percentile are both within ±3.0 points of T0.

| part | raw | **cond** (graded) | sliced |
|---|---|---|---|
| round cantilever | 0 of 18 (reads nothing: every element of the full-length strips is above `MAX_ASPECT`) | 9 of 18 | 12 of 18 |
| T7 fillet | 13 of 72 | 9 of 72 | 5 of 72 |
| T8 r 0.5 | 17 of 48 | 5 of 48 | 7 of 48 |
| T8 r 1 | 15 of 48 | 7 of 48 | 2 of 48 |
| T8 r 2 | 16 of 48 | 16 of 48 | 8 of 48 |
| groove | 32 of 72 | 18 of 72 | 21 of 72 |
| hook | 17 of 24 | 0 of 24 | 0 of 24 |
| **all** | **110 of 330** | **64 of 330** | **55 of 330** |

**The pre-declared fit returns the empty gate.**
* Every passing cond reading has a failing reading at or below it on all five statistics: 1 − Q1,
  aspect p99, θ max, sag/h max and open + non-manifold edges. This was checked exactly. So no
  thresholds accept a passing reading without accepting a failing one.
* Example: T7 LC1 at h 0.5 on S15 fails at −14.2 points, with Q1 = 1, aspect p99 3.0, θ max 15.4°,
  sag/h 0.07 and no defects.
* Frozen: accept nothing.

### 17.3 Where a Δ comes from (exploratory, not pre-registered; `s29_seen_decomp.md`)

This was added after the fit and was not used by it.
* **T0x** is T0's own working-mesh elements read on each STL solve's displacement field.
* **Solve** = T0x − T0: the same elements on another voxelization of other facets.
* **Mesh** = arm − T0x: two element meshes on one field.

The table gives points of the reference (chip and card max), median per part and variant.

| share | medians by part and variant | within ±3 |
|---|---|---|
| solve | −1.0 … +1.9 on S5 / S15 / S30, except the groove's S30 (−7.8) and the 30° cantilever (+12.5, a 12-gon's own stress); SC +2.7 … +17.1 | 145 of 220 |
| mesh, raw | −6.7 … +15.5 | 96 of 208 |
| mesh, cond | −3.0 … +65.1 | 60 of 220 |
| mesh, sliced | −2.5 … +26.4 | 54 of 220 |

* **The element mesh at the hot spot dominates, in both directions:**
  * at h 0.5, S15 / S30 read 5 … 10 points *below* T0's elements, the same in all three arms. The
    15–30° fillet facets are under h, so every conditioner passes them through, and the facets
    themselves are the elements;
  * at h 0.25, splitting them reads *higher*: sliced +14 … +16, cond +3 … +20, raw −1 … +5;
  * slivers left by dec. 3 add noise: cond S5 at h 0.25 reads +19.6, with 0 of 26 within ±3.
* **It is not a size offset against T0.** In the scored regions T0's elements are the smallest:
  median region max edge 0.56 h at h 0.5, against 0.76–0.87 h for the arms.
* **Determinism:** a rerun reproduces every pre-registered reading. 17 of 1 074 rows differ in the
  6th–7th digit (the hook at h 0.25, at most 0.0003 points).

### 17.4 Stage B: held-out parts and real exports (`s29_held.md`)

* **Held-out parts:** the U-notch and V-notch, each as S5 / S15 / S30 / SC.
* **Real exports:** seven files.
  * Stefan's CAD defaults:
    * the groove: coarse 410, medium 1 396 and fine 21 600 triangles;
    * the hook: coarse 1 006 and fine 4 168;
    * a new Ø12 U-notch, 0.4 mm wide with root r 0.2: 12 096.
  * `hook5 v3.stl` (SpaceClaim): 17 658.
* **Runs:** both h at three placements: the app grid, an offset of (½, 0, 0)·h and an offset of
  (¼, ¼, ¼)·h. That is 702 graded readings per arm.

**P1 is vacuous.** The frozen gate accepts 0 of 702 readings, so no accepted reading can fail. The
acceptance rate is 0 % on every variant and every export, by construction. The arms without a gate:

| part | raw | **cond** | sliced | cond Δ max, median [range] |
|---|---|---|---|---|
| U-notch | 82 of 216 | 59 of 216 | 50 of 216 | +6.7 [−14.5 … +109.1] |
| V-notch | 58 of 216 | 42 of 216 | 32 of 216 | +9.8 [−16.7 … +95.1] |
| groove exports | 50 of 162 | 10 of 162 | 30 of 162 | +21.3 [−11.0 … +202.1] |
| hook exports | 23 of 54 | 4 of 54 | 1 of 54 | +12.3 [+2.5 … +75.4] |
| new U-notch export | 24 of 54 | 16 of 54 | 23 of 54 | +11.5 [+0.1 … +127.7] |
| **all** | **237 of 702** | **131 of 702** | **136 of 702** | |

The real exports. Δ max vs T0 in points, median [range], chip and card:

| export | raw | cond | sliced |
|---|---|---|---|
| groove coarse (410) | +1.8 [−18.1 … +25.8] | +36.6 [−9.9 … +202.1] | +3.0 [−17.6 … +27.9] |
| groove medium (1 396) | +0.1 [−9.0 … +11.1] | +13.7 [−1.8 … +49.7] | +9.0 [−4.2 … +30.5] |
| groove fine (21 600) | +7.4 [−1.6 … +14.8] | +65.5 [+15.0 … +120.3] | +8.8 [−1.4 … +16.5] |
| hook coarse (1 006) | +0.4 [−6.3 … +6.7] | +16.6 [+3.0 … +28.1] | +20.4 [+2.1 … +28.2] |
| hook fine (4 168) | +8.1 [+3.7 … +14.5] | +27.2 [+13.2 … +75.4] | +10.8 [+6.3 … +15.1] |
| `hook5 v3.stl` (17 658) | +2.3 [+0.3 … +3.7] | +4.6 [+2.6 … +9.6] | +8.3 [+4.5 … +12.2] |
| new U-notch (12 096) | +2.6 [−7.9 … +15.7] | +41.1 [+0.1 … +127.7] | +5.7 [−0.0 … +18.0] |

* **The raw STL working mesh is closest to T0 on every export.** Both conditioners read higher.
* **A shared grid origin does not remove the solve share.** At the offset placements every arm's
  grid starts at T0's lower bound. Even so, the solve share is within ±3 in only 87 and 109 of 156,
  against 95 of 156 at the app grid. The facets make the two solves differ, not the grid placement.
* **Held-out parts with thin gaps.** The U-notch at h 0.5, and the new 0.4 mm U-notch at both h, are
  bridged in the global model (§15.4, §28.6). There T0 itself reads down to −84 % and −94 % of the
  reference. P1 is relative to T0, so these runs still count.

### 17.5 The deep-probe arm (dec. 8, report only)

A1eq's deepest reading, as an error % against the reference. The STEP arm here is not
re-tessellated.

| part | STEP | raw STL | conditioned (dec. 3) |
|---|---|---|---|
| seen: shafts and groove (stage A) | −5.1 … +10.2 | −33.1 … +16.4 | −33.1 … +31.1 |
| seen: hook (stage A, S5 … SC) | +0.9 … +1.7 | +1.4 … +27.3 | +2.9 … +46.5 |
| U-notch | −48.2 … +8.9 | −60.5 … +0.1 | −60.5 … +2.5 |
| V-notch | −4.8 … +7.3 | −19.0 … +2.9 | −19.0 … +11.6 |
| groove exports (coarse / medium / fine) | +1.3 … +10.5 | +2.2 … +10.1 / −5.6 … −0.7 / −1.6 … +1.0 | +1.7 … +30.8 / −5.7 … +9.5 / −1.9 … +1.7 |
| `hook5 v3.stl` | +0.5 … +2.0 | −0.7 … +2.8 | +0.2 … +4.9 |
| hook coarse / fine | +0.5 … +2.0 | +12.5 … +21.4 / −0.2 … +2.4 | +8.6 … +30.5 / +0.5 … +4.6 |

* **On `hook5 v3.stl` the probe reads the throat wall within about a point of STEP**, at every h and
  placement.
  * The open observation (A1eq 12.67 MPa where cells read 20.30, Stefan's screenshot) does not
    reproduce with the bench's click rule.
  * It needs his project file, as `s28stl` concluded.
* **On coarse STL facets the probe is unreliable**: −33 … +27 % on the raw working mesh the app
  uses, −33 … +46 % conditioned. That is §28 dec. 10's facet note, measured, in both directions. Conditioning the surface does not help it, because A1eq reads the facets' own normals.

### 17.6 Verdict and STOP

* **P1: vacuous.** The gate fitted on the seen set accepts nothing, so no held-out reading was
  accepted and none could fail. That is not a pass in any useful sense. The pre-registered
  consequence is that the feature is useless whatever P1 says, and that is Stefan's call.
* **Why no gate can work, on this evidence:**
  * at a concentration, the shell's peak is not invariant to the element mesh at the ±3-point
    level. On one identical displacement field, well-shaped meshes of the same surface read
    5 … 65 points apart, in both directions;
  * T0 is one such mesh among several, not a reference;
  * Q1–Q5 describe whether a mesh is *good*, and all of these meshes are good.
* **The raw STL working mesh is the closest of the three arms to T0**: 34 % within ±3 held out,
  against 19 % for each conditioner. Conditioning makes the reading worse, not better.

**STOP** for Stefan's decision (DESIGN §29.4 step 5). No app change was made: `web/` and
`filasim-wasm` are untouched.

