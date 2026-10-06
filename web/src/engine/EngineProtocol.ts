// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Single source of truth for the main-thread ⇄ engine-worker protocol.
//! `EngineRequests` maps each op name to the payload that accompanies
//! `{ id, op }` on the wire; `EngineResponses` maps it to the `data` of the
//! ok reply. The worker types its incoming message as `EngineWorkerRequest`
//! (with an exhaustiveness check on the switch) and its replies against the
//! response map; `EngineClient.call` is generic over both. Adding an op
//! therefore means: one entry in EACH map (a missing response entry is a
//! compile error at the typed reply helpers), one switch case in the worker
//! (the `never` default catches a forgotten one), and one one-line method on
//! EngineClient.

import type { CheckReport, CylFit, LoadedModel, SolveStats, VoxelInfo } from "../types";
import type {
  BuildSimOptions,
  BuildSimStats,
  ModalAnalysisResult,
  ModalOptions,
  ModalProgress,
  OptimizeOptions,
  OptimizeOutput,
  OptPhase,
  OptProgress,
  OptRegion,
  PrintedOptions,
  PrintedStats,
  SlicerFlavor,
} from "./EngineClient";

/** Op with no payload beyond `{ id, op }`. */
export type Empty = Record<never, never>;

/** Wire form of one boundary condition (`setBcs`): a `Bc` with the UI-only
 *  fields dropped and the tris copied so the originals stay with the UI. */
export interface BcPayload {
  kind: string;
  tris: Uint32Array;
  force?: number[];
  pressure?: number;
  stiffness?: number;
  axes?: boolean[];
  disp?: number[];
  /** Cylindrical support: locked LOCAL directions [radial, tangential, axial]. */
  cylDof?: boolean[];
  moment?: number[];
  // Inertial loads (DESIGN §16). `accel` is the resolved world acceleration
  // vector (mm/s²); the worker SUMS every active accel entity into one vector
  // for `set_accel`. Masses carry their value + CG + coupling.
  accel?: number[];
  massGrams?: number;
  point?: number[];
  behavior?: string;
}

/** Request payloads — the fields that travel WITH `{ id, op }`. */
export interface EngineRequests {
  load: { bytes: ArrayBuffer; name: string };
  /** Pre-tessellated import (STEP via the meshStep worker, DESIGN §18):
   *  indexed mesh in mm + DENSE per-triangle CAD-face/solid ids. `bytes` are
   *  the ORIGINAL file bytes, kept worker-side verbatim for project save. */
  loadMesh: {
    positions: Float32Array;
    indices: Uint32Array;
    faceOfTri: Uint32Array;
    solidOfTri: Uint32Array;
    bytes: ArrayBuffer;
    name: string;
  };
  /** Rigid transform: `matrix` = [r00..r22 row-major, tx, ty, tz] in mm. */
  transform: { matrix: number[] };
  resegment: { angle: number };
  useCadFaces: Empty;
  /** Original (pre-refinement, pose-followed) soup — viewport edge source. */
  originalPositions: Empty;
  /** ORIGINAL tri index per working-mesh tri (display-refinement parents,
   *  identity when unrefined) — the assembly display→source identity. */
  refinementParents: Empty;
  setMaterial: { e0: number; nu: number; density: number; strength: number; strengthZ: number; shearStrengthZ?: number };
  setResolution: { cells: number };
  setVoxelSize: { h: number };
  setBcs: { bcs: BcPayload[] };
  fitCylinder: { tris: Uint32Array };
  voxelInfo: Empty;
  voxelMesh: Empty;
  voxelMeshCut: {
    plane: { normal: [number, number, number]; constant: number } | null;
    wall: number;
    /** Top/bottom shell thickness in mm (layers × layer height). */
    topBottomMm: number;
    /** Uniform infill % for interior-cell density (optimized densities
     *  win when an optimization result exists). */
    infillPct: number;
  };
  check: Empty;
  solve: Empty;
  solveOptimized: Empty;
  setSnapWall: { wall: number };
  setCompositeSkin: { on: boolean };
  setSmoothStress: { on: boolean };
  setMaterialStress: { on: boolean };
  setSurfaceRecovery: { on: boolean };
  setCancelBuffer: { buf: SharedArrayBuffer };
  setProgressBuffer: { buf: SharedArrayBuffer };
  /** PrintedOpts object — serialized to JSON for the wasm API. */
  solvePrinted: { opts: PrintedOptions };
  /** BuildSimOpts object — serialized to JSON for the wasm API. */
  buildSim: { opts: BuildSimOptions };
  /** ModalOpts object — serialized to JSON for the wasm API. */
  modalAnalysis: { opts: ModalOptions };
  /** "bonded" (on bed) | "released" (off bed). */
  setBuildState: { state: "released" | "bonded" };
  /** OptimizeOptions object — serialized to JSON for the wasm API. */
  optimize: { opts: OptimizeOptions };
  densityShape: { threshold: number };
  resmooth: { iters: number };
  setIsoThreshold: { threshold: number; smoothIters: number };
  resultField: { kind: string };
  /** DESIGN §27.6 — the whole-model SURFACE reading: stress computed on the CAD
   *  triangles with σ·n = 0 imposed. Same layout as `resultField` (one value per
   *  soup vertex), NaN on BC patches and wherever the shell could not read. */
  surfaceField: { kind: string };
  peelField: { kind: "peel" | "peelshear" };
  peelMap: { kind: "peel" | "peelshear" };
  inherentStrainVoxels: { layerMax: number; shrinkXy: number; shrinkZ: number };
  /** `solidBody`: mask hull/field to the Part Topo RETAINED cells (results
   *  on the optimized shape). Both calls must pass the same flag. */
  voxelResults: { solidBody: boolean };
  voxelResultField: { kind: string; solidBody: boolean };
  sectionVolume: { kind: string };
  stashResult: { resultId: string };
  activateResult: { resultId: string };
  clearResults: Empty;
  clearLoadCases: Empty;
  addLoadCase: { weight: number };
  transformMatrix: Empty;
  exportProject: { manifest: string; modelEntry: string; includeResults: boolean };
  openProjectModel: { bytes: ArrayBuffer };
  openProjectRestore: Empty;
  vertexDensity: Empty;
  exportThreeMf: { slicer: SlicerFlavor; thumbnail: Uint8Array | null };
  exportColorThreeMf: {
    kind: string;
    lo: number;
    hi: number;
    steps: number;
    colors: string[];
    thumbnail: Uint8Array | null;
  };
  /** Modifier-free slicer project: the part as positioned/oriented for the
   *  analysis. `optimized` ships the Part Topo body instead of the import. */
  exportPositionedThreeMf: {
    slicer: SlicerFlavor;
    thumbnail: Uint8Array | null;
    baseDensity: number;
    perimeters: number;
    topBottomLayers: number;
    optimized: boolean;
  };
  exportStls: Empty;
  exportSolidStl: Empty;
  /** Orientation sweep (DESIGN §15): fold `ids` result stashes worst-case
   *  ([] = current solution) over the ±90° pitch/roll hemisphere. */
  orientationSweep: { ids: string[]; stepDeg: number };
  /** Per-vertex layer-adhesion SF for one build direction (preview recolor).
   *  `surface` picks the sampling: STL soup, or voxel hull (per-cell crisp,
   *  constraint-ring cells NaN → painted grey). */
  layerSfField: { dir: [number, number, number]; ids: string[]; surface: "stl" | "voxel" };
  /** Toggle the shear term of the layer criterion (display-side derived). */
  setLayerShear: { on: boolean };
  /** Settings Optimizer sweep (DESIGN §20): search uniform print settings for
   *  the lightest print that still clears the safety-factor target. */
  settingsSweep: { opts: SettingsSweepOptions };
  /** Criterion SF of the LIVE result (read-only — no solve, no invalidation). */
  criterionSf: { measure: "material" | "layer" | "both" };
  /** Support reactions of the live analysis solution (read-only). */
  reactionForces: Empty;
  /** Local refinement (DESIGN §27): price a box without voxelizing anything. */
  refinePlan: {
    x: number;
    y: number;
    z: number;
    halfCells: number;
    refine: number;
    cellCap: number;
  };
  /** Local refinement: voxelize the box, drive its artificial cut faces from
   *  the live solution and solve it — twice on a printed model (walls resolved
   *  + parent material inherited), once on a solid one. `printed` null = a
   *  solid (CAD-ideal) result. */
  localRefine: {
    x: number;
    y: number;
    z: number;
    halfCells: number;
    refine: number;
    cellCap: number;
    /** The field the viewport is showing — picks the headline quantity. */
    kind: string;
    /** Which reading to produce (§27.6). Omitted = "voxel", the shipping path. */
    mode: RefineMode;
    printed: PrintedOptions | null;
    /** §28: read a Solid voxel box with A1eq + the resolution gate (default
     *  on in the engine). `false` keeps the plain §27 reading. */
    deep?: boolean;
  };
  /** §28 dec. 8: which CAD faces the box at this point needs re-tessellated
   *  finer, and how — priced from the working mesh, nothing solved. */
  refineRetess: {
    x: number;
    y: number;
    z: number;
    halfCells: number;
    refine: number;
    /** The import's global meshStep options. */
    normalDev: number;
    maxEdge: number;
  };
  /** §28 dec. 9: hand the engine a re-tessellation of the part (analysis
   *  frame, dense CAD face ids) for the NEXT `localRefine`. */
  setRefineSurface: { positions: Float32Array; indices: Uint32Array; faceOfTri: Uint32Array };
  /** A copy of the STEP bytes the engine holds for the loaded model (the
   *  source a re-tessellation runs on); null when the model is not a STEP. */
  stepSource: Empty;
  /** DESIGN §28.6: the thin-gap scan over the whole part (needs a grid). */
  gapReport: Empty;
  /** DESIGN §28.6: centres of the cells that leave the in-body gaps
   *  unresolved, for the Mesh view to paint red. */
  gapCells: Empty;
  /** The refined box drawn in place: either its own voxel hull or the part
   *  surface clipped to the box, both carrying the refined field. */
  refineOverlay: { kind: string; surface: RefineSurface };
  clearRefine: Empty;
}

export type Op = keyof EngineRequests;

/** Loaded-model payload as the worker actually builds it: `LoadedModel` plus
 *  the mesh-object count (3MF only analyzes the largest object; UI warns when
 *  > 1) and the disconnected-body count (the solver can't join separate
 *  bodies; UI warns when > 1). */
export type LoadedModelData = LoadedModel & { meshObjects: number; bodyCount: number };

/** Patch segmentation update (resegment / useCadFaces). */
export interface PatchUpdate {
  patchIds: Uint32Array;
  patchCount: number;
}

/** solve-family reply: stats + per-soup-vertex displacements. */
export interface SolveResult<S = SolveStats> {
  stats: S;
  displacements: Float32Array;
}

/** Volumetric section payload for the capped section view: the recovered
 *  nodal scalar over the FULL solution grid (gap-filled — safe to sample
 *  anywhere inside the part), the padded nodal displacements (the cap
 *  shader un-deforms its sample point with them), the grid layout, and the
 *  interior (solid-cell) extremes with their locations. `values` is empty
 *  and `range` null for displacement kinds — the shader derives those from
 *  `disp` directly. */
export interface SectionVolume {
  values: Float32Array;
  disp: Float32Array;
  /** Node counts per axis (nx+1, ny+1, nz+1). */
  dims: [number, number, number];
  /** Grid origin (mm); node i sits at origin + i·h. */
  origin: [number, number, number];
  h: number;
  range: {
    min: number;
    max: number;
    minAt: [number, number, number];
    maxAt: [number, number, number];
  } | null;
}

/** Response `data` per op (`void` = the generic `{ id, ok: true }` ack). */
export interface EngineResponses {
  load: LoadedModelData;
  loadMesh: LoadedModelData;
  transform: { positions: Float32Array; bbox: number[] };
  resegment: PatchUpdate;
  useCadFaces: PatchUpdate;
  originalPositions: Float32Array;
  refinementParents: Uint32Array;
  setMaterial: void;
  setResolution: void;
  setVoxelSize: void;
  setBcs: void;
  fitCylinder: CylFit;
  voxelInfo: VoxelInfo;
  voxelMesh: { hull: Float32Array; edges: Float32Array; info: VoxelInfo };
  voxelMeshCut: { hull: Float32Array; density: Float32Array; edges: Float32Array; info: VoxelInfo };
  check: CheckReport;
  solve: SolveResult;
  solveOptimized: SolveResult;
  setSnapWall: void;
  setCompositeSkin: void;
  setSmoothStress: void;
  setMaterialStress: void;
  setSurfaceRecovery: void;
  setCancelBuffer: void;
  setProgressBuffer: void;
  solvePrinted: SolveResult<PrintedStats>;
  buildSim: SolveResult<BuildSimStats>;
  modalAnalysis: { result: ModalAnalysisResult; displacements: Float32Array };
  setBuildState: SolveResult<{ maxDisplacement: number }>;
  optimize: OptimizeOutput;
  densityShape: { positions: Float32Array; indices: Uint32Array; density: Float32Array };
  resmooth: { regions: OptRegion[] };
  setIsoThreshold: { regions: OptRegion[] };
  resultField: Float32Array;
  surfaceField: Float32Array;
  peelField: Float32Array;
  peelMap: { positions: Float32Array; values: Float32Array };
  inherentStrainVoxels: {
    hull: Float32Array;
    values: Float32Array;
    edges: Float32Array;
    max: number;
    nz: number;
  };
  voxelResults: {
    positions: Float32Array;
    displacements: Float32Array;
    edges: Float32Array;
    edgeDisplacements: Float32Array;
  };
  voxelResultField: Float32Array;
  sectionVolume: SectionVolume;
  stashResult: void;
  activateResult: Float32Array;
  clearResults: void;
  clearLoadCases: void;
  addLoadCase: void;
  transformMatrix: number[];
  exportProject: Uint8Array;
  /** `model` for STL/3MF projects (built in the worker). STEP projects come
   *  back as `stepModel` instead — the embedded original bytes, which the
   *  main thread runs through the meshStep worker and feeds to `loadMesh`
   *  (the engine worker can't tessellate STEP; DESIGN §18). The project
   *  stays staged for `openProjectRestore` in both shapes. */
  openProjectModel:
    | { manifest: string; model: LoadedModelData; stepModel?: undefined }
    | { manifest: string; model?: undefined; stepModel: { bytes: ArrayBuffer; name: string } };
  openProjectRestore: { restoredResults: string[]; hasDesign: boolean };
  vertexDensity: Float32Array;
  exportThreeMf: Uint8Array;
  exportColorThreeMf: Uint8Array;
  exportPositionedThreeMf: Uint8Array;
  exportStls: Uint8Array;
  exportSolidStl: Uint8Array;
  orientationSweep: OrientationSweepResult;
  layerSfField: Float32Array;
  setLayerShear: void;
  settingsSweep: SettingsSweepResult;
  criterionSf: CriterionSfResult;
  reactionForces: (ReactionForce | null)[];
  refinePlan: RefinePlan;
  localRefine: RefineResult;
  refineRetess: RefineRetessFace[];
  setRefineSurface: void;
  stepSource: Uint8Array | null;
  gapReport: GapReport;
  gapCells: { centers: Float32Array; h: number };
  refineOverlay: RefineOverlay;
  clearRefine: void;
}

/** Which surface the RESULTS view paints, and with which reading.
 *
 *  - `stl`     — the part's smooth surface, carrying the CELL field sampled onto
 *                it. The long-standing default.
 *  - `voxel`   — the analysis hull, exact nodal displacements, per-cell values.
 *  - `surface` — DESIGN §27.6: stress computed ON the CAD triangles with
 *                σ·n = 0 imposed. Same geometry as `stl`, a DIFFERENT physical
 *                quantity — which is why it carries its own field cache and
 *                cannot share one with `stl`.
 *
 *  `surface` is offered only on a STEP import, only for stress/SF fields, and
 *  never while a section plane is cutting (the closure is false on a cut face). */
export type ResultSurface = "stl" | "voxel" | "surface";

/** How a local refinement reads the stress (DESIGN §27.6).
 *
 *  - `voxel`   — re-voxelize the box at h/N and re-solve it. The shipping path.
 *  - `surface` — no solve at all: read the EXISTING displacement field on the
 *                part's own CAD triangles, with σ·n = 0 imposed exactly. Needs a
 *                fine, well-shaped tessellation, hence the STEP-import gate.
 *  - `both`    — re-solve the box, then read the surface off ITS field. */
export type RefineMode = "voxel" | "surface" | "both";

/** Which surface a refinement is drawn on (§27 dec. 15). `stl` is the part's
 *  own CAD surface clipped to the box — what the feature is read off; `voxel`
 *  is the sub grid's hull, which shows the mesh the number came from. */
export type RefineSurface = "stl" | "voxel";

/** `refineOverlay`: the box drawn in place. `edges` is empty for the part
 *  surface (there are no cell edges to draw). Displacements ride along so the
 *  overlay deflects with the deformed view instead of hanging at rest. */
export interface RefineOverlay {
  positions: Float32Array;
  edges: Float32Array;
  values: Float32Array;
  displacements: Float32Array;
  edgeDisplacements: Float32Array;
}

/** `refinePlan`: what a box would cost, before anything is voxelized. */
export interface RefinePlan {
  lo: [number, number, number];
  hi: [number, number, number];
  /** Sub cell size (mm). */
  h: number;
  cells: number;
  overCap: boolean;
  cellCap: number;
}

/** One quantity the refinement reports (DESIGN §27 dec. 13). */
export interface RefineField {
  /** "s1" | "vm" | "sf". */
  kind: string;
  /** The refined extreme over the SCORED cells — max for a stress, min for SF. */
  value: number;
  /** The global's reading of the same quantity over the same box. */
  global: number;
  deltaPct: number;
  /** Un-recovered (conservative) extreme; null for the safety factor. */
  bound: number | null;
  band: number | null;
  /** "resolved" | "marginal" | "unresolved"; null for the safety factor. */
  quality: string | null;
  /** Is the extreme cell wall/skin, or infill? A peak inside infill is a
   *  homogenized-continuum value at a scale far below the infill's own period
   *  (§27 dec. 7) — real material it is not. */
  inWall: boolean;
  at: { x: number; y: number; z: number };
}

/** One quantity read on the part SURFACE (§27.6). Deliberately a different
 *  shape from `RefineField`: a surface element has no recovered-vs-raw band
 *  (there is no cut cell to recover) and no wall/infill provenance (it is always
 *  wall — that is the modelling assumption), and it carries instead the
 *  extreme-value check a per-triangle peak needs. */
export interface RefineShellField {
  /** "s1" | "vm" | "sf". */
  kind: string;
  /** The extreme over the scored elements — max for a stress, min for SF. */
  value: number;
  /** The 99.9th percentile of the same set (0.1st for SF). Far from `value`
   *  means the headline rests on ONE element, not on a field. */
  robust: number;
  /** What the CELL field says about the same quantity over the same box. */
  global: number;
  deltaPct: number;
}

/** The surface-shell block of a refinement (§27.6). A shell has no solve, so
 *  its trustworthiness lives in the mesh statistics instead of a residual. */
export interface RefineShell {
  /** Was it read off the refined sub grid, or off the global one? */
  onSubmodel: boolean;
  fields: RefineShellField[];
  trisTotal: number;
  trisOk: number;
  trisScored: number;
  /** Dropped as slivers — their constant-strain gradient is noise. */
  skippedSliver: number;
  /** Dropped for want of a fully-active displacement sample at depth. */
  skippedUnsupported: number;
  /** Read only after a sideways nudge along the surface (rim elements, whose
   *  probe runs parallel to a NEIGHBOURING face's staircase). They report the
   *  stress a fraction of a cell away, so a sharp edge reads slightly low. */
  shifted: number;
  /** Largest nudge actually used, in cells. */
  shiftMax: number;
  /** Element edge length in units of the cell size. Well under ~0.2 and the
   *  elements differentiate inside one cell; well over ~2 and they average
   *  across cells and wash the peak out. */
  edgeHMin: number;
  edgeHMean: number;
  edgeHMax: number;
  /** max|σ·n| / max|σ|. Zero BY CONSTRUCTION — a non-zero value is a bug in the
   *  tangent frame, not a property of the load. */
  tractionResidual: number;
}

/** §28 dec. 8: one CAD face the probe wants tessellated finer. */
export interface RefineRetessFace {
  /** Dense CAD face id (the import's `faceOfTri` numbering). */
  face: number;
  /** The face's smallest curvature radius inside the box (mm). */
  rhoMm: number;
  /** The cell its facets must not exceed (mm). */
  hTarget: number;
  /** meshStep `normalDeviation` for this face (degrees). */
  normalDev: number;
  /** meshStep `maxEdge` for this face (mm). */
  maxEdge: number;
}

/** One solved box of a §28 deep probe. */
export interface RefineDeepLevel {
  h: number;
  driverH: number;
  cells: number;
  lo: [number, number, number];
  hi: [number, number, number];
  /** Scored surface triangles in the box, and how many of them were read —
   *  the hot zone (§28 dec. 3, amended). */
  scoredTris: number;
  readTris: number;
  /** "coarse" (one corner per cell: the gate only) or "full" (the headline). */
  depth: "coarse" | "full";
  /** The gate signal: A1eq's curvature radius at its peak, in this box's
   *  cells. null = infinite (flat) or no reading. */
  rhoCells: number | null;
  rhoMm: number | null;
  peak: { value: number; x: number; y: number; z: number } | null;
  /** The peak corner sits on a sharp CAD edge (quadratic refit). */
  peakCrease: boolean;
  driverSlip: number;
  faceStress: number;
  faceOk: boolean;
  iterations: number;
  converged: boolean;
}

/** One quantity of a §28 deep probe: A1eq's extreme over the deepest box's
 *  scored surface corners. */
export interface RefineDeepField {
  kind: string;
  value: number;
  at: { x: number; y: number; z: number };
  /** The deepest box's raw cell extreme of the same quantity. */
  cell: number;
  /** The global's cell reading over the same box. */
  global: number;
  deltaPct: number;
  /** §28 dec. 6: set when the feature is under-resolved — quote the
   *  conservative end (the upper stress, the lower SF). */
  interval: [number, number] | null;
}

/** The §28 deep-probe block (Solid results, Voxel method). */
export interface RefineDeep {
  reader: "A1eq";
  kind: string;
  gateCells: number;
  gateFired: boolean;
  nested: boolean;
  nestError: string | null;
  resolved: boolean;
  /** Which tessellation the box was voxelized and read on. */
  surface: "retessellated" | "imported";
  /** Why a re-tessellation handed over was NOT used (a BC covering part of a
   *  CAD face inside the box). */
  surfaceNote: string | null;
  stepImport: boolean;
  levels: RefineDeepLevel[];
  fields: RefineDeepField[];
  /** Front-end note on the re-tessellation step (set by the store, not the
   *  engine): what was refined, or why nothing was. */
  facets?: { faces: number; triangles: number; ms: number } | { skipped: string };
}

/** DESIGN §28.6: gaps the analysis grid has fewer than three cells across.
 *  A gap INSIDE one body (a notch, slot, slit or small hole) is not resolved
 *  by the global model, so stresses near it read low: that is the flag. A gap
 *  BETWEEN bodies is how an assembly fuses into one part: information only. */
export interface RefineGap {
  /** In-body narrow-gap wall ≥ h² in this region. */
  flagged: boolean;
  /** The analysis cell size the scan was made for (mm). */
  h: number;
  /** The narrowest in-body gap carrying ≥ h² of wall (mm), and where. */
  widthMm: number | null;
  at: { x: number; y: number; z: number } | null;
  cellsAcross: number | null;
  /** A voxel size that resolves it (width / 3). */
  resolvingH: number | null;
  /** Most of that wall is bridged (joined through solid cells) in this grid. */
  bridged: boolean;
  inBodyArea: number;
  inBodyBridgedArea: number;
  betweenArea: number;
  betweenBridgedArea: number;
}

/** `gapReport`: the scan over the whole part. */
export interface GapReport extends RefineGap {
  /** The scan's own time (0 when cached) and how many sites it found. */
  ms: number;
  sites: number;
}

/** `localRefine`: the card's whole payload. */
export interface RefineResult {
  /** Which reading this is. */
  mode: RefineMode;
  box: { lo: [number, number, number]; hi: [number, number, number]; h: number; cells: number };
  /** The CELL readings off the sub grid. EMPTY in `surface` mode, which solves
   *  nothing and therefore has no sub grid to read. */
  fields: RefineField[];
  /** The SURFACE reading. Null in `voxel` mode. */
  shell: RefineShell | null;
  headline: { refined: number; global: number } | null;
  /** Null on a solid model, where both material modes coincide. */
  attribution: {
    inherit: number;
    /** What resolution alone accounts for (inherit vs global). */
    resolutionPct: number;
    /** What resolving the wall added on top (re-derive vs inherit). */
    wallPct: number;
    /** The two runs disagree by more than twice the correction — the box is
     *  too small and the cut faces sit in material the driver never saw. */
    disagree: boolean;
  } | null;
  /** Null in `surface` mode: no solve, no driver, nothing to diagnose. */
  diag: {
    drivenNodes: number;
    undrivenNodes: number;
    /** max|u_sub − u_driver| over the driven nodes, relative. ~0 = the driver
     *  landed; this is where `|u|` shows up, since it is an INPUT here. */
    driverSlip: number;
    /** Relative stress disagreement in the shell just inside the driven faces. */
    faceStress: number;
    faceOk: boolean;
    excludedCells: number;
    scoredCells: number;
    /** The peak sits within a few cells of a box face — the concentration may
     *  extend outside the box. */
    peakNearFace: boolean;
  } | null;
  /** Null in `surface` mode. */
  solve: { iterations: number; converged: boolean } | null;
  surfaceRecovery: boolean;
  faceDisagreeLimit: number;
  /** §28: present when a Solid voxel box was read by A1eq. */
  deep?: RefineDeep | null;
  /** §28.6: the thin-gap scan summed over the (first) box. */
  gap?: RefineGap | null;
}

/** One support's reaction (`reactionForces`), in `setBcs` push order — `null`
 *  entries are loads. Sign convention: the force the support exerts ON the
 *  part, so summed over all supports it balances the applied loads. */
export interface ReactionForce {
  /** Resultant force (N). */
  force: [number, number, number];
  /** Resultant moment about `centroid` (N·mm). */
  moment: [number, number, number];
  /** Mean attached-node position (mm) — the arrow anchor. */
  centroid: [number, number, number];
  /** Attached node count (diagnostic). */
  nodes: number;
}

/** Orientation-sweep result: two n×n grids of min layer-adhesion SF (pitch
 *  and roll both −90°..+90°, index = iPitch·n + iRoll, roll fastest).
 *  `scored` excludes the constraint ring; `all` hides nothing. */
export interface OrientationSweepResult {
  n: number;
  stepDeg: number;
  scored: Float32Array;
  all: Float32Array;
  cellsSeen: number;
  cellsKept: number;
  scoredCells: number;
  /** Orientation-independent material (von Mises) SF floor across the folds. */
  materialSfMin: number;
}

/** orientationSweep: per-chunk progress (pixels done / total). */
export interface SweepProgress {
  done: number;
  total: number;
}

/** Settings Optimizer request (DESIGN §20). Line width / layer height / the
 *  pattern's E(ρ) law come from the current print settings and are HELD —
 *  only walls and infill are searched. */
export interface SettingsSweepOptions {
  sfTarget: number;
  sfMeasure: "material" | "layer" | "both";
  exponent: number;
  coeff: number;
  lineWidth: number;
  layerHeight: number;
  /** Wall counts to consider; omit for the full 1–8 band. */
  walls?: number[];
  /** Infill fractions (0..1) to consider; omit for the full 13-step grid. A
   *  single value + `mode: "full"` verifies exactly those settings. */
  densities?: number[];
  /** "search" = the bisection + weight-pruning driver; "full" = backfill the
   *  whole walls × density landscape. */
  mode?: "search" | "full";
  /** Full-map mode: [wallIndex, densityIndex] pairs already solved. */
  skip?: [number, number][];
}

/** One solved landscape cell. */
export interface SettingsCandidate {
  wall: number;
  wallIndex: number;
  /** Infill fraction (0..1) — the grid value, already a 5 % step. */
  density: number;
  densityIndex: number;
  topBottomLayers: number;
  massGrams: number;
  /** SF_crit of the envelope (min over included load steps). */
  sf: number;
  sfPerStep: number[];
  maxDisplacement: number;
  converged: boolean;
  feasible: boolean;
}

/** Where the delivered design comes closest to failing — the worst SCORED
 *  cell of the criterion field (support singularity already excluded). */
export interface CriterionWorst {
  x: number;
  y: number;
  z: number;
  sf: number;
}

export interface SettingsSweepResult {
  walls: number[];
  densities: number[];
  candidates: SettingsCandidate[];
  /** The delivered settings — the lightest feasible candidate, or the best
   *  achievable one when the target is out of reach. */
  winner: SettingsCandidate | null;
  feasible: boolean;
  bestSf: number;
  target: number;
  sfMeasure: string;
  /** Wall counts skipped because their lightest print already outweighed the
   *  best feasible candidate — reported, never silent. */
  prunedWalls: number[];
  /** The search stopped on its opening CEILING PROBE: the strongest print the
   *  band can deliver (most walls, densest infill) already missed the target,
   *  so nothing lighter can hold it — one solve instead of the whole sweep. */
  ceilingStop: boolean;
  solves: number;
  loadSteps: number;
  /** Cells the BC singularity exclusion removed from the criterion (§20 dec. 5). */
  excludedCells: number;
  scoredCells: number;
  lineWidth: number;
  layerHeight: number;
  /** Mass of the 100 % print at the winner's wall count. */
  massSolidGrams: number | null;
  fullMap: boolean;
  /** Where the WINNER binds — pinned in the viewport after the search. */
  worst: CriterionWorst | null;
  /** Same as the winner's `sf` (see CriterionSfResult). */
  rawMin: number;
  /** Stress-riser ratio at the winner's binding cell (see CriterionSfResult). */
  riserRatio: number | null;
}

/** `criterionSf`: the §17/§20 criterion of the LIVE result — no solve, nothing
 *  invalidated. Used to verify a delivery on the real (snapped) mesh. */
export interface CriterionSfResult {
  /** SF_crit — the MINIMUM of the criterion field (§17 dec. 4, 2026-07-25).
   *  Identical to the value the viewport's min marker shows on `sfx`/`sfmx`/
   *  `sfzx`: one number, one picture. */
  sf: number;
  /** Same value as `sf` since the 0.2 %-volume trim was retired; kept so the
   *  older two-number call sites keep compiling. */
  rawMin: number;
  /** How sharply the field climbs away from the binding cell (mean SF in a
   *  ±2-cell box ÷ the minimum). ~1 = a broad weak region, SF_crit is a
   *  converged property of the part. Well above 1 = the number is sitting on a
   *  notch tip and WILL fall as the mesh is refined — the app says so instead
   *  of trimming it away. Null when nothing is scored. */
  riserRatio: number | null;
  excludedCells: number;
  scoredCells: number;
  worst: CriterionWorst | null;
}

/** settingsSweep progress. The FIRST push carries the landscape axes so the
 *  panel can draw the empty grid immediately; every later push is one solved
 *  candidate, and arrives with that candidate's per-soup-vertex safety-factor
 *  field for the live preview. */
export type SettingsSweepProgress =
  | {
      phase: "begin";
      done: number;
      total: number;
      walls: number[];
      densities: number[];
      target: number;
    }
  | {
      phase: "candidate";
      done: number;
      total: number;
      wall: number;
      wallIndex: number;
      density: number;
      densityIndex: number;
      topBottomLayers: number;
      sf: number;
      massGrams: number;
      feasible: boolean;
    };

// ---- wire envelopes ----

/** Main thread → worker. */
export type WorkerRequest<O extends Op> = { id: number; op: O } & EngineRequests[O];

/** Union of every request — the worker's incoming message type. */
export type EngineWorkerRequest = { [O in Op]: WorkerRequest<O> }[Op];

/** Success reply; `data` is absent for void ops (the generic ack). */
export interface WorkerOkMessage {
  id: number;
  ok: true;
  data?: EngineResponses[Op];
}

/** Failure reply; `error` is the thrown message (matched for "cancelled"). */
export interface WorkerErrorMessage {
  id: number;
  ok: false;
  error: string;
}

// ---- progress pushes (worker → main thread, outside request/response) ----

/** Per-layer build-sim progress payload. */
export interface BuildSimProgress {
  done: number;
  total: number;
  maxU: number;
}

/** optimize: per-iteration stats + evolving density/skeleton buffers, OR a
 *  buffer-less `{phase: …}` status push narrating a silent pipeline stage. */
export interface OptimizeProgressMessage {
  id: number;
  progress: true;
  data: OptProgress | OptPhase;
  density?: Float32Array;
  skelPositions?: Float32Array;
  skelIndices?: Uint32Array;
  skelDensity?: Float32Array;
}

/** buildSim: per-layer progress + (on throttled frames) the deformed
 *  activated voxel hull (positions in `density`, normalised |u| in
 *  `skelPositions` — the field names are the shared wire slots). */
export interface BuildSimProgressMessage {
  id: number;
  progress: true;
  data: BuildSimProgress;
  density: Float32Array;
  skelPositions: Float32Array;
}

/** modalAnalysis: per-outer-iteration progress + current frequencies. */
export interface ModalProgressMessage {
  id: number;
  progress: true;
  data: ModalProgress;
}

/** What the client's onmessage sees: any progress push. Every specific
 *  progress message above is assignable to this loose envelope. */
export interface WorkerProgressMessage {
  id: number;
  progress: true;
  data:
    | OptProgress
    | OptPhase
    | BuildSimProgress
    | ModalProgress
    | SweepProgress
    | SettingsSweepProgress;
  density?: Float32Array;
  skelPositions?: Float32Array;
  skelIndices?: Uint32Array;
  skelDensity?: Float32Array;
}

/** Worker → main thread: every message the client can receive. */
export type EngineWorkerMessage = WorkerOkMessage | WorkerErrorMessage | WorkerProgressMessage;

/** Rejection type for engine calls. `message` is the worker's error string
 *  verbatim (store code keeps matching on it); `code` classifies it —
 *  "cancelled" when the wasm solve bailed on the user's stop request (the
 *  Rust loops throw a message containing "cancelled", matched exactly like
 *  the store's `/cancelled/i` tests), "internal" for everything else. */
export class EngineError extends Error {
  readonly code: "cancelled" | "internal";

  constructor(message: string) {
    super(message);
    this.code = /cancelled/i.test(message) ? "cancelled" : "internal";
  }
}
