// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

import { create } from "zustand";
import {
  engine,
  type OptimizeOutput,
  type OptPhase,
  type OptRegion,
  type OptSummary,
  type PrintedOptions,
  type SlicerFlavor,
} from "./engine/EngineClient";
import { EngineSession } from "./engine/EngineSession";
import type {
  CriterionWorst,
  GapReport,
  LoadedModelData,
  RefineMode,
  RefineOverlay,
  RefineDeep,
  RefinePlan,
  RefineResult,
  RefineSurface,
  ResultSurface,
  SectionVolume,
  SettingsCandidate,
  SettingsSweepResult,
} from "./engine/EngineProtocol";
import {
  isStepName,
  looksLikeStep,
  meshstepSupportsFaceOverrides,
  stepImporter,
  stepImportNotices,
  type AssemblyTreeNode,
  type StepFaceOverride,
  type StepMeshPayload,
  type StepTessOpts,
} from "./engine/StepImporter";
import {
  cadTriangleColors,
  composeTransform,
  computeFeatureEdges,
  exactCylinderForSelection,
  IDENTITY_TRANSFORM,
  selectionFaceIds,
  transformDir,
  transformPoint,
  transformPoints,
  trisForFaceIds,
  type StepFaceInfo,
  type StepManifestInfo,
} from "./engine/stepSelection";
import { buildBinaryStl, connectedBodies, isIdentityTransform } from "./engine/assembly";
import { SAMPLE_BCS, SAMPLE_FILE, SAMPLE_MESH, SAMPLE_NOTICE, sampleUrl } from "./sampleModel";
import { ENVELOPE_STEP, FieldServer, isEnvelope, resultIsSolidBody } from "./engine/FieldServer";
import type {
  Bc,
  BcKind,
  ForceMode,
  CheckReport,
  LoadedModel,
  LoadStep,
  LoadStepOverride,
  Material,
  PatternCurve,
  PatternKey,
  ReactionDisplay,
  ResolutionKey,
  SolveStats,
  VoxelInfo,
} from "./types";
import {
  DEFAULT_CURVES,
  DEFAULT_MATERIALS,
  isIsotropic,
  isotropicMaterial,
  migratePattern,
  normalizeMaterial,
  RESOLUTIONS,
  RESULT_FIELDS,
} from "./types";
import {
  BUILTIN_CUBIC,
  describeMerge,
  isPhysicalRatios,
  loadPropsLibrary,
  mergeImport,
  parseFilaprops,
  savePropsLibrary,
  uniqueSetName,
  type InfillPropertySet,
  type TiRatiosData,
} from "./infillProps";
import { shrinkFromPhysics, ROOM_TEMP_C } from "./materials";
import { fitCylinderFromSelection } from "./cylinderFit";
import { CONTOUR_BANDS, CONTOUR_BANDS_MIN, CONTOUR_BANDS_MAX, jet, bandHexColors } from "./viewer/colormaps";
import {
  type QuantityKind,
  type UnitPrefs,
  PRESETS,
  DEFAULT_PRESET,
  QUANTITY_KINDS,
  QUANTITIES,
  setActiveUnits,
  convertUnitToCanonical,
  format as formatQ,
} from "./units";

/** Color 3MF export bands map 1:1 to slicer filament slots — Bambu/Orca cap. */
export const COLOR_STEPS_MIN = 2;
export const COLOR_STEPS_MAX = 16;

export type Tool = "orbit" | "select" | "brush" | "place" | "pickdir";
export type ViewMode = "setup" | "mesh" | "deformed" | "density" | "infill";

// ---- persisted user settings (materials + infill stiffness curves) ----

const SETTINGS_KEY = "sig.settings.v1";

/** Density-level configuration (⚙ Settings, persisted per browser). */
export interface LevelSettings {
  /** Printability floor in % — graded mode's pinned bottom level. */
  floorPct: number;
  /** Densest allowed graded level in %. */
  capPct: number;
  /** Auto = place levels from the optimized field; manual = fixed list. */
  mode: "auto" | "manual";
  /** Manual levels in % (used when mode === "manual"). */
  manual: number[];
  /** Printability floor for the binary (hollow/solid) mode in %. */
  binaryFloorPct: number;
}

const DEFAULT_LEVELS: LevelSettings = {
  floorPct: 10,
  capPct: 70,
  mode: "auto",
  manual: [10, 40, 70],
  binaryFloorPct: 5,
};

interface PersistedSettings {
  materials: Material[];
  curves: Record<PatternKey, PatternCurve>;
  levels: LevelSettings;
  /** One-shot upgrade marker: saves written before the isotropic-materials
   *  feature lack it, and loading such a save appends the isotropic
   *  built-ins once. Present ⇒ the user's list is theirs (deleting every
   *  isotropic material sticks). */
  seededIsotropic?: boolean;
}

function loadSettings(): PersistedSettings {
  const fallback: PersistedSettings = {
    materials: DEFAULT_MATERIALS.map((m) => ({ ...m })),
    curves: { cubic: { ...DEFAULT_CURVES.cubic } },
    levels: { ...DEFAULT_LEVELS, manual: [...DEFAULT_LEVELS.manual] },
  };
  try {
    const raw = localStorage.getItem(SETTINGS_KEY);
    if (!raw) return fallback;
    const p = JSON.parse(raw) as Partial<PersistedSettings>;
    if (Array.isArray(p.materials) && p.materials.length) {
      fallback.materials = p.materials
        .filter((m) => m && typeof m.e0 === "number" && m.e0 > 0)
        .map((m) => {
          // Pre-strength saves: default to the PLA-ish 50 MPa.
          const strength = typeof m.strength === "number" && m.strength > 0 ? m.strength : 50;
          return normalizeMaterial({
            name: String(m.name),
            process: m.process === "isotropic" ? "isotropic" : undefined,
            e0: m.e0,
            nu: m.nu,
            density: m.density,
            strength,
            // Pre-anisotropy saves: layer adhesion ≈ 70% of σₜ.
            strengthZ:
              typeof m.strengthZ === "number" && m.strengthZ > 0
                ? m.strengthZ
                : Math.round(0.7 * strength),
            // Interlayer shear (DESIGN §15): optional measured value; absent
            // = the engine derives 0.6·strengthZ.
            shearStrengthZ:
              typeof m.shearStrengthZ === "number" && m.shearStrengthZ > 0
                ? m.shearStrengthZ
                : undefined,
            // Pre-build-sim saves: default to a ~0.5% process shrink.
            shrink: typeof m.shrink === "number" && m.shrink > 0 ? m.shrink : 0.005,
            // Pre-anisotropy saves: Z shrink ≈ half the in-plane value.
            shrinkZ:
              typeof m.shrinkZ === "number" && m.shrinkZ > 0
                ? m.shrinkZ
                : 0.5 * (typeof m.shrink === "number" && m.shrink > 0 ? m.shrink : 0.005),
            // Pre-plasticity saves: yield ≈ 90% of σₜ (rough printed value).
            yieldStrength:
              typeof m.yieldStrength === "number" && m.yieldStrength > 0
                ? m.yieldStrength
                : Math.round(0.9 * strength),
            // Optional thermal data (physics-derived build-sim shrink). Old
            // saves simply lack it — the raw-shrink legacy path applies.
            tLock: typeof m.tLock === "number" ? m.tLock : undefined,
            cte: typeof m.cte === "number" && m.cte > 0 ? m.cte : undefined,
            cteZ: typeof m.cteZ === "number" && m.cteZ > 0 ? m.cteZ : undefined,
            // Stress–strain / plasticity fields (chart-only; dormant for solves).
            ultimateStrength:
              typeof m.ultimateStrength === "number" && m.ultimateStrength > 0
                ? m.ultimateStrength
                : undefined,
            tangentModulus:
              typeof m.tangentModulus === "number" && m.tangentModulus > 0
                ? m.tangentModulus
                : undefined,
            strainAtRupture:
              typeof m.strainAtRupture === "number" && m.strainAtRupture > 0
                ? m.strainAtRupture
                : undefined,
          });
        });
      if (!fallback.materials.length) fallback.materials = DEFAULT_MATERIALS.map((m) => ({ ...m }));
      // Saves predating isotropic materials: append the new built-ins once.
      if (p.seededIsotropic !== true && !fallback.materials.some((m) => isIsotropic(m))) {
        fallback.materials.push(
          ...DEFAULT_MATERIALS.filter((m) => isIsotropic(m)).map((m) => ({ ...m }))
        );
      }
    }
    // Retired patterns in a stored settings blob are ignored (DESIGN §22).
    for (const k of ["cubic"] as PatternKey[]) {
      const c = p.curves?.[k];
      if (c && typeof c.coeff === "number" && typeof c.exponent === "number") {
        fallback.curves[k] = { coeff: c.coeff, exponent: c.exponent };
      }
    }
    const l = p.levels;
    if (l && typeof l === "object") {
      if (typeof l.floorPct === "number") fallback.levels.floorPct = clampPct(l.floorPct, 5, 30);
      if (typeof l.capPct === "number") fallback.levels.capPct = clampPct(l.capPct, 40, 100);
      if (l.mode === "manual") fallback.levels.mode = "manual";
      if (Array.isArray(l.manual)) {
        const m = l.manual.filter((v) => typeof v === "number" && v >= 1 && v <= 100);
        if (m.length >= 2) fallback.levels.manual = m;
      }
      if (typeof l.binaryFloorPct === "number") {
        fallback.levels.binaryFloorPct = clampPct(l.binaryFloorPct, 3, 15);
      }
    }
  } catch {
    // corrupted storage: keep defaults
  }
  return fallback;
}

function clampPct(v: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, Math.round(v)));
}

/** Budget slider band of the active optimization mode/goal. In match mode
 *  the slider is the REFERENCE uniform infill %, which lives in the graded
 *  printable band regardless of fill mode. */
export function budgetBounds(s: {
  optMode: "graded" | "binary" | "solid";
  goal: "budget" | "match" | "strength" | "frequency";
  levelSettings: LevelSettings;
}): [number, number] {
  // Solid topology: the budget is the RETAINED VOLUME fraction of the design
  // domain, not an infill density — its own band.
  if (s.optMode === "solid") return [5, 80];
  if (s.goal === "match") return [s.levelSettings.floorPct, s.levelSettings.capPct];
  return s.optMode === "binary"
    ? [s.levelSettings.binaryFloorPct, 90]
    : [s.levelSettings.floorPct, s.levelSettings.capPct];
}

// ---- result set (Results-view switcher + staleness) ----

/** The TYPE of a retained result. A result's full identity is (kind, load
 *  step) — see `ResultEntry.id` / `resultStashId`. */
/** Refinement tiers (DESIGN §27 dec. 4): h/2, h/4 (default), h/8. */
export const REFINE_TIERS = [2, 4, 8] as const;
export type RefineTier = (typeof REFINE_TIERS)[number];

/** Default box half-width in GLOBAL cells (§27 dec. 3) — the conservative end
 *  of the ±1.5×/±3× feature-size rule for a driver of unknown quality. */
export const REFINE_HALF_CELLS = 8;
export const REFINE_HALF_MIN = 3;
export const REFINE_HALF_MAX = 32;

/** Hard ceiling on sub cells per run. Measured, not guessed: the sub grid plus
 *  its multigrid hierarchy runs about 210 bytes per cell in the wasm heap
 *  (`eps` + two TI weight fields + the padded node vectors + every coarse
 *  level), so 8 M cells is ~1.7 GB — the most a 32-bit wasm heap can carry
 *  alongside the global model without an allocation failure that would take the
 *  session's result with it. Two runs go sequentially, so this bounds the peak. */
export const REFINE_CELL_CAP = 8_000_000;

/** The live refinement's UI state. */
export interface RefineUi {
  /** The clicked point, in analysis (undeformed) world mm. */
  at: [number, number, number];
  /** Where the click landed, in client pixels — the box marker, not the card. */
  screen: { x: number; y: number };
  /** Card position in client pixels. It docks out of the way rather than over
   *  the point: the box IS the thing being looked at, and anchoring the panel
   *  to it puts the panel on top of it. Dragged by the header from there. */
  card: { x: number; y: number } | null;
  halfCells: number;
  tier: RefineTier;
  /** How the stress is read (§27.6). Only offered on a STEP import. */
  mode: RefineMode;
  /** Which surface the box is drawn on (§27 dec. 15). */
  surface: RefineSurface;
  /** The box, priced without voxelizing anything — updates live with the slider. */
  plan: RefinePlan | null;
  /** Null until it has been run. */
  result: RefineResult | null;
  /** Value range of what is actually DRAWN in the box, so "fit to visible" can
   *  fit to the refinement rather than to the whole part it sits in. */
  range: [number, number] | null;
  /** The result id + field the refinement was read off, so the card can be
   *  dropped the moment either changes. */
  resultId: string | null;
  field: string;
  busy: boolean;
  /** What the running refinement is doing right now (§28: re-tessellating the
   *  faces in the box, then solving), for the card's run button. */
  stage: string | null;
  error: string | null;
}

export type ResultKind =
  | "optimized"
  | "uniform"
  | "solid"
  | "asprinted"
  // The §20 settings optimizer's delivery, retained so the winner can be
  // inspected like any other result instead of taken on faith.
  | "settings"
  | "modal";

/** Monotonic input epochs. A result is stale when an epoch it depends on has
 *  advanced past the value it was built at. Grid/geometry changes are NOT
 *  epochs — they DROP the result set (the stashed node grid no longer matches). */
export interface ResultEpochs {
  /** Loads & supports (BCs). */
  loads: number;
  /** Material properties. */
  material: number;
  /** As-printed knobs: print infill, pattern, shells, snap-off skin. */
  print: number;
  /** Optimization knobs: budget, goal, mode, levels, symmetry, skin… */
  opt: number;
}

const ZERO_EPOCHS: ResultEpochs = { loads: 0, material: 0, print: 0, opt: 0 };

/** A provenance-card cell: a plain string, or a CANONICAL value tagged with its
 *  quantity kind so the card formats it in the live display unit (the rows are
 *  built once at solve time, so unit-bearing ones must stay reformattable). */
export type ProvVal =
  | string
  | { v: number; kind: QuantityKind; prefix?: string; suffix?: string };

/** One retained result: metadata for the dropdown + the provenance card.
 *  The displacement/stress data itself lives in the engine stash (keyed by id)
 *  and in the worker's per-result solution. */
export interface ResultEntry {
  /** Engine stash key = the result's full identity. Single load step: the bare
   *  `kind` (byte-identical to the pre-load-step model + old project files).
   *  Multiple steps: `${kind}::${loadStepId}` (see `resultStashId`). */
  id: string;
  kind: ResultKind;
  /** Which load step this result was solved for. */
  loadStepId: string;
  /** Step name at build time — labels the viewer's load-step selector. */
  loadStepName: string;
  /** Dropdown label, e.g. "Optimized · graded 24%". */
  label: string;
  /** Headline outputs for the provenance card. */
  maxDisplacement: number;
  massGrams: number | null;
  /** Min safety factor (as-printed only; null = not computed). */
  minSf: number | null;
  converged: boolean;
  /** Provenance card title + rows (the settings the result was built with). */
  provTitle: string;
  provRows: [string, ProvVal][];
  /** Epoch stamps at build time — diffed against the live epochs for staleness. */
  epochs: ResultEpochs;
}

/** Min SF of one design: min over the part, and which limit governs there. */
export interface DesignMinSf {
  minSf: number;
  governs: "layer" | "material";
}

/** The margin-of-safety comparison trio (see AppState.optMinSf). Null members
 *  were not computed (missing stash, or the design vanished mid-run). */
export interface OptMinSf {
  optimized: DesignMinSf | null;
  uniform: DesignMinSf | null;
  solid: DesignMinSf | null;
}

/** Fixed display order in the dropdown. */
const RESULT_ORDER: ResultKind[] = [
  "optimized",
  "uniform",
  "settings",
  "asprinted",
  "solid",
  "modal",
];

/** Engine stash key for a (kind, load step). With a single load step we keep
 *  the BARE kind so the stash key, the result roster, and saved `.filasim`
 *  files are byte-identical to the pre-load-step model. Only once a project has
 *  more than one step do results become per-step (`kind::stepId`). */
function resultStashId(kind: ResultKind, stepId: string, singleStep: boolean): string {
  return singleStep ? kind : `${kind}::${stepId}`;
}

// The envelope pseudo-step sentinel (`ENVELOPE_STEP`) and `isEnvelope` live in
// engine/FieldServer.ts with the client-side envelope reduction they gate.

/** Append an "Envelope · worst case" pseudo-step to every kind that has ≥2 real
 *  load-step results (a single step has nothing to envelope). The entry carries
 *  worst-case headline numbers (max |u|, min SF) for the provenance card. */
function withEnvelope(results: ResultEntry[], steps: LoadStep[]): ResultEntry[] {
  const out = results.filter((r) => !isEnvelope(r)); // rebuild envelopes fresh
  const kinds: ResultKind[] = [];
  for (const r of out) if (!kinds.includes(r.kind)) kinds.push(r.kind);
  for (const kind of kinds) {
    // Modal "steps" are independent mode shapes — a worst-case envelope across
    // different modes is meaningless, so modal never gets one.
    if (kind === "modal") continue;
    const group = out.filter((r) => r.kind === kind);
    if (group.length < 2) continue;
    const maxDisplacement = Math.max(...group.map((r) => r.maxDisplacement));
    const sfs = group.map((r) => r.minSf).filter((v): v is number => v != null);
    const minSf = sfs.length ? Math.min(...sfs) : null;
    const label = group[0].label;
    out.push({
      id: `${kind}::${ENVELOPE_STEP}`,
      kind,
      loadStepId: ENVELOPE_STEP,
      loadStepName: "Envelope · worst case",
      label,
      maxDisplacement,
      massGrams: group[0].massGrams,
      minSf,
      converged: group.every((r) => r.converged),
      provTitle: `${group[0].provTitle.split(" · ")[0]} · envelope`,
      provRows: [
        ["Load steps", `${group.length} combined`],
        ["Reduction", "max field · min SF, per point"],
      ],
      epochs: { ...group[0].epochs },
    });
  }
  return out;
}

/** Order results by kind, then by their load step's position (so the per-step
 *  entries of one kind stay in step order in the selector). The envelope's
 *  sentinel step id isn't in `steps`, so it sorts AFTER the real steps. */
function sortResults(results: ResultEntry[], steps: LoadStep[]): ResultEntry[] {
  const stepIdx = (id: string) => {
    const i = steps.findIndex((s) => s.id === id);
    return i < 0 ? steps.length : i;
  };
  return [...results].sort(
    (a, b) =>
      RESULT_ORDER.indexOf(a.kind) - RESULT_ORDER.indexOf(b.kind) ||
      stepIdx(a.loadStepId) - stepIdx(b.loadStepId)
  );
}

/** A result is stale when a dependency epoch has advanced. Displacement stays
 *  correct (the stash is self-contained); stress may be inconsistent — which is
 *  exactly why it's badged "re-run". */
export function resultStale(e: ResultEntry, ep: ResultEpochs): boolean {
  if (ep.loads !== e.epochs.loads || ep.material !== e.epochs.material) return true;
  if (e.kind === "asprinted") return ep.print !== e.epochs.print;
  // The settings result carries its OWN walls/infill in its provenance, so the
  // live print settings moving (not least because Apply just wrote them) does
  // not invalidate it — only loads/material do, and those are checked above.
  if (e.kind === "settings") return false;
  if (e.kind === "solid") return false; // depends on grid+loads+material only
  // Modal modes depend on grid+loads+material (checked above) and, for the
  // as-printed model, the print settings — never on the optimized design.
  if (e.kind === "modal") return ep.print !== e.epochs.print;
  return ep.opt !== e.epochs.opt; // optimized + uniform
}

/** Cheap fingerprint of the loads/supports — changes whenever a BC is added,
 *  removed, re-parameterized, or re-painted. */
function bcFingerprint(bcs: Bc[]): string {
  return bcs
    .map((b) => {
      let triSum = 0;
      for (let i = 0; i < b.tris.length; i++) triSum = (triSum + b.tris[i]) >>> 0;
      return [b.kind, b.tris.length, triSum, b.axes?.join(""), b.force?.join(","), b.pressure, b.stiffness,
        b.accel?.join(","), b.massGrams, b.point?.join(","), b.behavior].join(",");
    })
    .join("|");
}

function saveSettings(
  materials: Material[],
  curves: Record<PatternKey, PatternCurve>,
  levels: LevelSettings
) {
  try {
    localStorage.setItem(
      SETTINGS_KEY,
      JSON.stringify({ materials, curves, levels, seededIsotropic: true })
    );
  } catch {
    // storage full/blocked: settings just won't persist
  }
}

const initialSettings = loadSettings();

// ---- infill property library (DESIGN §24) ----
// Loaded after the legacy settings so a pre-§24 user-calibrated curve can be
// migrated into a user set instead of silently reverting.
const initialLibrary = loadPropsLibrary(initialSettings.curves.cubic);

/** The active property set, or null when the session runs on "project
 *  values" — a loaded pre-§24 project whose curve matches no library set. */
function activePropertySet(st: {
  propertySets: InfillPropertySet[];
  activeSetId: string | null;
}): InfillPropertySet | null {
  return st.activeSetId
    ? (st.propertySets.find((s) => s.id === st.activeSetId) ?? null)
    : null;
}

/** TI constants an as-printed solve should carry (DESIGN §24.1 dec. 3):
 *  the active set's ratios, or the built-in cubic's when the session runs on
 *  project values — exactly what pre-§24 projects ran with. `undefined` when
 *  the anisotropic model is off (isotropic path, ratios ignored anyway). */
function activeTiRatios(st: AppState): TiRatiosData | undefined {
  if (!st.anisotropicInfill) return undefined;
  return { ...(activePropertySet(st) ?? BUILTIN_CUBIC).ratios };
}

/** The legacy `curves` field mirrors the active set's magnitude law so every
 *  pre-§24 consumer (solve calls, project save, the optimizer's EvalLaw) keeps
 *  reading the right values without knowing sets exist. */
function mirrorCurves(s: InfillPropertySet): Record<PatternKey, PatternCurve> {
  return { cubic: { ...s.curve } };
}

// ---- display-unit preference (per-user UI pref, NOT in the project file) ----
// See docs/units-design.md §5: lives in localStorage, identical across projects;
// later moves to the user account when accounts land.

const UNIT_KEY = "sig.units.v1";

/** Load the saved unit selection, dropping any stale unit ids (renamed/removed
 *  in a later registry) back to the default preset's choice. */
function loadUnitPrefs(): UnitPrefs {
  const base: UnitPrefs = { ...PRESETS[DEFAULT_PRESET].units };
  try {
    const raw = localStorage.getItem(UNIT_KEY);
    if (!raw) return base;
    const p = JSON.parse(raw) as Partial<UnitPrefs>;
    for (const k of QUANTITY_KINDS) {
      const id = p[k];
      if (id && QUANTITIES[k].units.some((u) => u.id === id)) base[k] = id;
    }
  } catch {
    // corrupted storage: keep the default preset
  }
  return base;
}

function saveUnitPrefs(prefs: UnitPrefs) {
  try {
    localStorage.setItem(UNIT_KEY, JSON.stringify(prefs));
  } catch {
    // storage full/blocked: selection just won't persist
  }
}

const initialUnitPrefs = loadUnitPrefs();
// Prime the format chokepoint's module mirror before the first render.
setActiveUnits(initialUnitPrefs);

// ---- STL import unit (one-time bake to canonical mm; see units-design §8) ----
// STL is unitless — a 1×1×1 file is either 1 mm or 1 inch and the file can't
// say which. The IMPORT unit (a one-time, irreversible bake) is decoupled from
// the DISPLAY unit (reversible). Persisted separately from the display prefs.

const IMPORT_KEY = "sig.import.v1";

interface ImportPrefs {
  /** Last chosen import unit id (a length-unit id). */
  unit: string;
  /** Show the picker on each STL import (false = "don't ask again"). */
  ask: boolean;
}

function loadImportPrefs(): ImportPrefs {
  const base: ImportPrefs = { unit: "mm", ask: true };
  try {
    const raw = localStorage.getItem(IMPORT_KEY);
    if (!raw) return base;
    const p = JSON.parse(raw) as Partial<ImportPrefs>;
    if (p.unit && QUANTITIES.length.units.some((u) => u.id === p.unit)) base.unit = p.unit;
    if (typeof p.ask === "boolean") base.ask = p.ask;
  } catch {
    // corrupted: keep defaults
  }
  return base;
}

function saveImportPrefs(unit: string, ask: boolean) {
  try {
    localStorage.setItem(IMPORT_KEY, JSON.stringify({ unit, ask }));
  } catch {
    // storage blocked: just won't persist
  }
}

const initialImportPrefs = loadImportPrefs();

/** Commit a new unit selection: update the format chokepoint's module mirror,
 *  persist it, and bump `unitRev` so pure-format components re-render even though
 *  no canonical data changed. */
function applyUnitPrefs(set: SetState, get: () => AppState, prefs: UnitPrefs) {
  setActiveUnits(prefs);
  saveUnitPrefs(prefs);
  set({ unitPrefs: prefs, unitRev: get().unitRev + 1 });
  // The 3D overlays are imperative (not React) — refresh them so they re-render
  // in the new unit immediately, not only on the next camera move: the min/max
  // marker labels and the pinned value callouts.
  if (get().showExtremes) sceneEvents.onShowExtremes?.(true, fieldUnit(get().resultField));
  sceneEvents.onUnitsChanged?.();
}

interface AppState {
  // workflow navigation (step rail): 1 Model … 6 View & export
  activeStep: number;
  // model
  fileName: string | null;
  model: LoadedModel | null;
  segAngle: number;
  /** Where surface patches come from: dihedral crease angle, or (STEP only)
   *  exact BREP faces. Defaults to "cad" when the import provides faces. */
  segSource: "angle" | "cad";
  // interaction
  tool: Tool;
  brushRadius: number;
  // bcs
  bcs: Bc[];
  activeBcId: string | null;
  /** FEA load steps (load cases) — see DESIGN §13. A fresh model has exactly
   *  one step with empty overrides, so the single-case setup is unchanged; a
   *  table appears in the UI only once a 2nd step is added. The shared `bcs`
   *  hold geometry/baseline; each step overrides per-BC active/force/pressure. */
  loadSteps: LoadStep[];
  /** Which load step is being edited / shown. Always a valid `loadSteps` id. */
  activeLoadStepId: string;
  // physics
  material: Material;
  materials: Material[];
  /** Legacy mirror of the ACTIVE property set's magnitude law (see
   *  `mirrorCurves`) — kept so pre-§24 consumers and the project format stay
   *  unchanged. Never edit directly; it follows `activeSetId`. */
  curves: Record<PatternKey, PatternCurve>;
  /** Infill property library (DESIGN §24): built-in first, then user/imported
   *  sets. Persisted per browser (built-in injected, not stored). */
  propertySets: InfillPropertySet[];
  /** Active set driving solves; null = "project values" (a loaded pre-§24
   *  project whose curve matches no library set — built-in ratios apply). */
  activeSetId: string | null;
  propsManagerOpen: boolean;
  /** Material manager modal (the material-library surface — Settings keeps
   *  only the entry button). */
  materialsManagerOpen: boolean;
  resolution: ResolutionKey | "custom";
  /** Cell size h in mm when resolution = "custom" (0 = not yet chosen —
   *  initialized from the current grid on first selection). */
  customH: number;
  // print properties (step 3 · Properties) — shared by the as-printed
  // Analyze solve, the optimizer's skin model, and the 3MF export
  pattern: PatternKey;
  perimeters: number;
  lineWidth: number; // mm
  /** Solid top/bottom shells: count × layerHeight = shell thickness.
   *  0 = none (open-top showpieces — the infill shows). */
  topBottomLayers: number;
  layerHeight: number; // mm
  /** Uniform interior infill % "as printed" — the slicer setting. */
  printInfill: number;
  /** Snap the voxel size to wall/k so the skin is k exact cell layers. */
  snapVoxel: boolean;
  /** Composite skin: blend part-wall surface cells (skin fraction) instead
   *  of rounding the skin to whole voxel layers — thin walls stay
   *  representable on coarse grids. Off = legacy whole-layer skin. */
  compositeSkin: boolean;
  /** Model sparse infill as transversely isotropic (DESIGN §22). */
  anisotropicInfill: boolean;
  /** What "Solve once" analyzes: the print, the CAD-ideal solid, or the FDM
   *  build simulation (inherent-strain warp + bed peel). */
  analyzeMode: "printed" | "solid" | "buildsim";
  /** Analyze-tab analysis type: a static linear solve, or a modal (natural-
   *  frequency) analysis. Orthogonal to `analyzeMode` (printed vs solid stiffness
   *  applies to both). */
  analysisType: "static" | "modal";
  /** Number of modes to compute in a modal run (1–20). */
  modalModeCount: number;
  /** Free-free modal: run an UNCONSTRAINED part (soft-anchored), discarding the
   *  6 rigid-body modes. For parts with no supports. */
  freeFree: boolean;
  /** Active top-level workspace: structural Simulate & Optimize, or Build Sim. */
  appMode: "optimize" | "buildsim";
  /** Build-sim: which state to deform by (off-bed sprung shape or on the bed). */
  buildState: "released" | "bonded";
  /** Build-sim bed temperature (°C) — sent as tBed when the active material
   *  carries thermal data (tLock + cte). Process setting, not material. */
  buildBedTemp: number;
  /** Build-sim chamber temperature (°C) — sent as tChamber when the active
   *  material carries thermal data. */
  buildChamberTemp: number;
  /** Build-sim live progress (activated layers); null when not running. */
  buildProgress: { done: number; total: number } | null;
  /** Both states of the last completed build sim, kept so the Show-state toggle
   *  can flip on bed ⇄ released with no re-solve. null until a build finishes
   *  (and after a workspace switch / new geometry). peakLift/peakShear are the
   *  bed-peel traction maxima (MPa, mesh-independent, uncalibrated). */
  buildResult: {
    bondedMax: number;
    releasedMax: number;
    densityAware: boolean;
    peakLift: number;
    peakShear: number;
  } | null;
  /** Extras of the last as-printed solve (results dock); null = solid run. */
  printedStats: PrintedSummary | null;
  /** Mesh view: color each cell by its element density (0–1: skin = 1,
   *  interior = infill ratio / optimized density, composite cells blended). */
  meshDensity: boolean;
  /** Mesh view (Build Sim): inherent-strain layer view — color cells by the
   *  per-element strain SOURCE and scrub the build height with `strainLayer`. */
  strainView: boolean;
  /** Current build layer shown in the inherent-strain view (1..strainLayerMax). */
  strainLayer: number;
  /** Total voxel layers (Z) of the analysis grid — the strain scrubber range. */
  strainLayerMax: number;
  /** Peak inherent-strain source in the current view (MPa, for the label). */
  strainPeakMPa: number;
  /** Smoothed stress display: fields nodal-averaged and evaluated on the
   *  true surface instead of flat per-cell (post-processing only). */
  smoothStress: boolean;
  /** Material (occupancy-decoupled) stress display: report the true material
   *  stress at finite-cell cut cells (eps ÷ occupancy) instead of the
   *  occupancy-scaled value — removes the curved-skin staircase stripes.
   *  Display-side only; the safety factor is unchanged. ALWAYS ON since
   *  2026-10-06: the occupancy-scaled alternative under-reads every cut cell,
   *  and the switch confused experts. The engine setter stays for tests. */
  materialStress: boolean;
  /** Paint the SURFACE-RECOVERED field instead of the raw read-back: every
   *  boundary cell shows a patch fit of the clean interior around it rather
   *  than its own staircase-polluted reading. Off by default — the fit is
   *  degree-1, so it reads a stress CONCENTRATION low (see the wasm
   *  `surface_recovery` note); the recovered value is still what the
   *  mesh-stability band is measured from. Display-side only. ALWAYS OFF
   *  since 2026-10-06 (no switch): painting a field that reads peaks low is
   *  the unsafe picture; the recovered value still feeds the band. */
  surfaceRecovery: boolean;
  /** Include the interlayer SHEAR term in the layer-adhesion criterion
   *  (DESIGN §15 dec. 1). Off = pure tension across the layers. Affects the
   *  sfz/sf fields, the orientation sweep and its preview — display-side
   *  derived, the solution stays valid. */
  layerShear: boolean;
  /** Discrete ("contour banded") result display: the color scale is quantized
   *  into fixed steps with hard edges (classic FEA contour bands) instead of a
   *  smooth gradient. Toggled by clicking the result legend bar. */
  bandedContour: boolean;
  /** Number of discrete steps when `bandedContour` is on — adjusted by
   *  scrolling the legend bar (clamped to CONTOUR_BANDS_MIN..MAX). */
  bandCount: number;
  // optimization inputs
  budget: number; // infill budget: target mean interior density in %
  smoothIters: number; // Taubin passes on modifier regions
  nBins: number;
  /** Minimum member size in mm (printability length scale); null = auto
   *  (4× line width). Drives the optimizer's density-filter radius so thin,
   *  unprintable members are smoothed away — mesh-independent. */
  minMemberMm: number | null;
  /** Optimization goal: stiffest at a mass budget, lightest at a target
   *  stiffness ("as stiff as uniform X%"), or lightest at a target safety
   *  factor (DESIGN §17). */
  goal: "budget" | "match" | "strength" | "frequency";
  /** Strength goal: required safety factor SF_crit (§17 dec. 1). Advisory —
   *  strengths come from preset/measured values and Gibson–Ashby scaling. */
  sfTarget: number;
  /** Strength goal: which SF the target applies to (§17 dec. 2) — in-plane
   *  material, layer adhesion, or the worst of both (default). */
  sfMeasure: "material" | "layer" | "both";
  /** Optimization mode: graded infill densities, binary (hollow/solid core),
   *  or solid topology (material removal — a new optimized shape). */
  optMode: "graded" | "binary" | "solid";
  /** Part Topo: keep the cells under loads/supports solid (default on). Off =
   *  pure topology optimization that may carve those regions too. */
  retainBc: boolean;
  /** Solid-mode self-supporting overhang filter (prints without supports). */
  selfSupport: boolean;
  /** Overhang angle from horizontal (degrees) for the self-supporting filter. */
  overhangDeg: number;
  /** Planar symmetry constraint for the optimizer. Plane n·p = c (n unit,
   *  world mm) — the gizmo's rings can tilt it off-axis. */
  symOn: boolean;
  symNormal: [number, number, number];
  symC: number;
  /** Solid-fill pattern written to the 3MF in binary mode. */
  solidPattern: "rectilinear" | "concentric";
  /** Density-level configuration (persisted with materials/curves). */
  levelSettings: LevelSettings;
  // run state
  busy: string | null;
  /** A meshStep STEP conversion is running (DESIGN §18) — the busy chip
   *  offers Stop, which terminates the import worker. */
  importingStep: boolean;
  error: string | null;
  notice: string | null;
  /** DESIGN §28.6: the analysis grid does not resolve a gap inside the part
   *  (set after a solve; its own banner, clickable). */
  gapAlert: GapReport | null;
  /** How many critical voxels the Mesh view is painting red (null = none). */
  gapShown: number | null;
  check: CheckReport | null;
  stats: SolveStats | null;
  hasResult: boolean;
  optProgress: {
    iteration: number;
    maxIter: number;
    pass?: number;
    passes?: number;
    /** Live f₁ (Hz) under the "frequency" goal (DESIGN §26); 0 otherwise. */
    f1Hz?: number;
  } | null;
  optSummary: OptSummary | null;
  /** Per-design min safety factor for the dock's margin-of-safety comparison
   *  (infill modes; worst load step for the optimized design). Computed after
   *  an optimize run from each design's own stashed eps, so the allowables
   *  scale with THAT design's densities. Lives and dies with `optSummary`. */
  optMinSf: OptMinSf | null;
  /** Validate Orientation (DESIGN §15): the finished sweep — two n×n grids of
   *  min layer-adhesion SF (scored = constraint ring excluded, all = nothing
   *  hidden), the stash ids it folded, and the orientation-independent
   *  material-SF floor for the readout. */
  orientSweep: {
    n: number;
    stepDeg: number;
    scored: Float32Array;
    all: Float32Array;
    ids: string[];
    materialSfMin: number;
  } | null;
  orientProgress: { done: number; total: number } | null;
  /** Selected heatmap pixel; non-null = display-only preview is active. */
  orientSel: { ip: number; ir: number } | null;
  /** Settings Optimizer (DESIGN §20): the finished walls × density landscape,
   *  its winner, and the honesty numbers (excluded cells, pruned wall counts,
   *  solve count). Deleted whenever an input it swept from changes. */
  settingsSweep: SettingsSweepResult | null;
  settingsProgress: { done: number; total: number } | null;
  /** The landscape WHILE it is being solved (DESIGN §20 dec. 10): the axes
   *  arrive with the first progress push, cells fill in one per solve. Null
   *  outside a run — the finished map lives in `settingsSweep`. */
  settingsLive: {
    walls: number[];
    densities: number[];
    target: number;
    cells: {
      wallIndex: number;
      densityIndex: number;
      sf: number;
      massGrams: number;
      feasible: boolean;
    }[];
  } | null;
  /** Minimum safety factor the settings search must clear (§20 dec. 2 — the
   *  app-wide SF convention, same number the plot and the §17 goal show). */
  settingsSfTarget: number;
  /** Set once the winner's settings are written into the print fields, with
   *  the As-Printed verification's own SF_crit on the final (re-snapped) grid
   *  — `ok` false means snapping cost enough to miss the target (§20 dec. 9). */
  settingsApplied: { wall: number; densityPct: number; sf: number; ok: boolean } | null;
  /** The plot state the auto criterion view (§20) replaced, restored the moment
   *  the user selects a different result — the banded orange/blue criterion
   *  plot belongs to the settings delivery, not to every result after it. */
  criterionViewPrev: {
    resultField: string;
    bandedContour: boolean;
    bandCount: number;
    legendMin: number | null;
    legendMax: number | null;
    showExtremes: boolean;
  } | null;
  /** DESIGN §27 — the live LOCAL REFINEMENT. One at a time, session-only, and
   *  dropped on any input change: it is a reading, not a result, so it has no
   *  staleness badge, no roster entry and nothing in the project file. */
  refine: RefineUi | null;
  /** A right-click that landed on a refinable surface, awaiting the "Refine
   *  here" confirmation. The menu step exists so the exaggeration can be
   *  dropped to 0 BEFORE the box is drawn: the pick is re-projected onto the
   *  undeformed geometry (that is where the analysis grid lives), so on an
   *  exaggerated part the box would otherwise appear detached from the surface
   *  that was clicked. */
  refineOffer: { at: [number, number, number]; screen: { x: number; y: number } } | null;
  /** Deformation exaggeration from before a refinement zeroed it — restored on
   *  close. Same handshake the reaction view uses (`reactionPrevDeform`). */
  refinePrevDeform: number | null;
  /** The legend from before a refinement reading pinned its critical end to
   *  the box's extreme (`prev`), and what it pinned (`applied`). Handed back
   *  when the reading goes away — unless the legend was changed meanwhile. */
  refineLegend: {
    prev: [number | null, number | null];
    applied: [number | null, number | null];
  } | null;
  /** Retained, selectable results for the Results view's switcher. */
  results: ResultEntry[];
  /** Which retained result the Results (deformed) view is showing — a
   *  `ResultEntry.id` (bare kind when single-step, else `kind::stepId`). */
  activeResultId: string | null;
  /** Live input epochs — diffed against each result's stamps for staleness. */
  resultEpochs: ResultEpochs;
  viewMode: ViewMode;
  /** Overlay the model's triangle mesh as a wireframe (Setup/Mesh views) so
   *  the input mesh quality can be inspected. */
  wireframe: boolean;
  /** Crease-aware smooth shading of the part surface (meshstep-viewer parity). */
  smoothShading: boolean;
  /** Feature-edge overlay: CAD face borders (STEP) / crease borders (STL). */
  featureEdges: boolean;
  /** Show the STEP file's CAD face colors on the part (colored models only). */
  cadColors: boolean;
  /** Dihedral threshold (degrees) for STL feature edges AND smooth-shading
   *  creases. STEP models use exact CAD borders instead. */
  edgeAngle: number;
  deformScale: number;
  animateDeformed: boolean;
  /** Display autoscale chosen by the viewer (deformation exaggeration base). */
  autoScale: number;
  voxelInfo: VoxelInfo | null;
  voxelMeshReady: boolean;
  settingsOpen: boolean;
  /** Load-steps manager modal (step on/off matrix + naming) — DESIGN §13. */
  loadStepsOpen: boolean;
  /** Imprint & privacy modal (German Impressumspflicht). */
  imprintOpen: boolean;
  /** Support/donation popup — shown when a run starts (unless suppressed). */
  supportOpen: boolean;
  /** Startup disclaimer (legal): shown every load unless skipped below. */
  disclaimerOpen: boolean;
  /** Dev/testing escape hatch (persisted in this browser). */
  disclaimerSkipped: boolean;
  /** Don't auto-load the bundled sample model on startup (persisted in this
   *  browser, toggled in the nerd log like the disclaimer skip). */
  sampleSkipped: boolean;
  /** The loaded model IS the startup sample (cleared by any user load) —
   *  the Model step's replace button pulses to point at the next step. */
  isSample: boolean;
  // ---- display units (presentation only; see docs/units-design.md) ----
  /** Per-quantity display-unit selection. The engine/store stay canonical;
   *  this only drives rendering + input conversion. */
  unitPrefs: UnitPrefs;
  /** Unit settings popover (clicked from the status-strip units chip). */
  unitsOpen: boolean;
  /** Bumped on every unit change so pure-format components re-render even when
   *  their underlying (canonical) data is unchanged. */
  unitRev: number;
  // ---- STL import unit (decoupled from display units; see units-design §8) ----
  /** Last chosen STL import unit (length-unit id); also the default for silent
   *  ("don't ask again") imports. */
  importUnit: string;
  /** Whether to show the import-unit picker on each STL open. */
  askImportUnit: boolean;
  /** STL awaiting a unit choice (picker open); null otherwise. */
  pendingImport: { name: string; bytes: ArrayBuffer } | null;
  /** STEP provenance of the loaded model, null for STL/3MF (DESIGN §18 M2/M3).
   *  `cadPatchIds` is the load-time CAD segmentation (dense face id per
   *  working triangle) — kept apart from `model.patchIds`, which follows the
   *  live segSource; `faceEntityIds` maps dense ids to the STEP file's own
   *  entity record numbers (the version-stable selection identity). `faces`
   *  carries per-face analytic metadata in the IMPORT frame; `toWorld` is the
   *  cumulative rigid transform since import (kept in lockstep with every
   *  `engine.transform`), composing them into current world space. */
  stepInfo:
    | (StepManifestInfo & {
        cadPatchIds: Uint32Array;
        faceEntityIds: Uint32Array;
        faces: StepFaceInfo[] | null;
        toWorld: number[];
        /** Baked per-working-triangle CAD colors (linear RGB) or null. */
        cadTriColors: Float32Array | null;
        /** Exact CAD border segments (IMPORT frame; transformed by `toWorld`
         *  on every push — the viewport feature-edge overlay). */
        featureEdges: Float32Array;
        /** Dense CAD face id per feature-edge segment — via face→solid this
         *  filters the overlay per body (deferred suppression) instantly. */
        featureEdgeFaces: Uint32Array;
      })
    | null;
  /** Assembly component list (multi-body STEP / STL / 3MF): one row per body,
   *  empty for single-body models. Row order matches the assembly cache's
   *  body labels; `active` bodies are analyzed, inactive ones are hidden and
   *  excluded (they reload the engine with a filtered mesh). */
  bodies: AssemblyBody[];
  /** STEP assembly hierarchy over the `bodies` indices (dense solid ids);
   *  null = flat list (STL/3MF, or a STEP without a product tree). */
  bodyTree: AssemblyTreeNode | null;
  /** Component toggles not yet applied to the engine. The rebuild is
   *  expensive, so it is DEFERRED to leaving the Model step — until then
   *  suppressed bodies are only hidden in the viewport. */
  bodiesPending: boolean;
  /** Densities of the extracted modifier regions (for the region list). */
  regionInfos: { density: number }[];
  regionVisible: boolean[];
  /** Isosurface density in % (0 = off for graded). For Part Topo / binary this
   *  is the export level too — the level the exported geometry is cut from the
   *  CONTINUOUS optimized field (separate from the budget). For graded it's a
   *  display-only cutaway. */
  densityThreshold: number;
  /** Target slicer for the project 3MF export. */
  exportSlicer: SlicerFlavor;
  /** Result field shown in the Deformed view ("u" or a stress/strain kind). */
  resultField: string;
  /** Surface the results are mapped on: smooth STL or the analysis voxels. */
  resultSurface: ResultSurface;
  /** Min/max of the active stress/strain field, for the legend. */
  fieldRange: { min: number; max: number } | null;
  /** Per-support reactions of the "reaction" result view (legend table +
   *  viewport arrows); null in every other view. */
  reactionForces: ReactionDisplay[] | null;
  /** `deformScale` before the reaction view forced it to 0 (undeformed),
   *  restored when the user leaves the view; null = no snapshot pending. */
  reactionPrevDeform: number | null;
  /** User override of the color scale (null = auto). */
  legendMin: number | null;
  legendMax: number | null;
  /** Mark the locations of the min/max values in the plot. */
  showExtremes: boolean;
  // Section plane.
  sectionOn: boolean;
  // "Log for nerds": solver/optimizer telemetry + convergence series.
  logOpen: boolean;
  logLines: LogLine[];
  /** One sample per optimizer iteration of the LAST/running optimization. */
  optSeries: OptIterSample[];
  /** MGCG residual history of the last plain solve (log-scale plot). */
  solveResiduals: number[];
  /** Relative-residual convergence target of the last solve — the plot's
   *  limit line. 0 until the first solve reports it. */
  solveTol: number;

  setActiveStep(n: number): void;
  /** Open a model. For an ambiguous STL it shows the import-unit picker (unless
   *  "don't ask again"); `unitId` set = use it directly (the picker's confirm). */
  /** `sampleCache` is the pre-tessellated mesh container for the bundled
   *  sample model — validated (and possibly discarded) by the import worker. */
  loadFile(name: string, bytes: ArrayBuffer, unitId?: string, sampleCache?: ArrayBuffer): Promise<void>;
  /** Fetch the bundled sample model and load it with its canned loads applied
   *  (startup default). Silently a no-op when the assets are missing or a
   *  user model beat it to the viewport. */
  loadSampleModel(): Promise<void>;
  /** Picker confirmed: bake the pending STL at `unitId`; `remember` = stop
   *  asking on future imports. */
  confirmImport(unitId: string, remember: boolean): void;
  /** Dismiss the import-unit picker without loading. */
  cancelImport(): void;
  /** Re-enable the import-unit picker ("don't ask again" undo). */
  setAskImportUnit(on: boolean): void;
  /** Rescale the loaded geometry in place (the "wrong import unit" escape
   *  hatch, e.g. ×25.4 / ÷25.4) and re-seat it on the plate. */
  rescaleModel(factor: number): Promise<void>;
  setSegAngle(angle: number): Promise<void>;
  /** Switch the surface-patch source (crease angle vs CAD faces). */
  setSegSource(src: "angle" | "cad"): Promise<void>;
  /** Component list: include/exclude one assembly body from the analysis.
   *  Instant (viewport-only hide) — the engine rebuild is deferred to
   *  leaving the Model step (applyPendingBodies). */
  setBodyActive(index: number, on: boolean): void;
  /** Batch include/exclude (group toggles, suppress/unsuppress all). */
  setBodiesActive(indexes: number[], on: boolean): void;
  /** Apply deferred component toggles: reload the engine with the pending
   *  mask (results reset, BCs on hidden bodies pause). No-op without pending
   *  changes. Returns false — and applies nothing — when EVERY body is
   *  suppressed (nothing left to analyze). */
  applyPendingBodies(): boolean;
  /** Component list row hover → tint that body in the viewport (null clears). */
  setBodyHover(index: number | null): void;
  /** Hierarchy hover: tint several bodies at once (a subassembly's set). */
  setBodyHoverIds(indexes: number[] | null): void;
  setTool(tool: Tool): void;
  /** Print-orientation tools (Model step): rotate 90° about a world axis,
   *  or place the clicked face on the build plate (face normal → −Z). */
  rotateModel(axis: "x" | "y" | "z"): Promise<void>;
  applyPlaceOnFace(normal: [number, number, number]): Promise<void>;
  /** Symmetry plane (Optimize step). */
  toggleSymmetry(): void;
  setSymAxis(axis: "x" | "y" | "z"): void;
  centerSymmetry(): void;
  /** Scene → store: the symmetry gizmo was dragged/rotated. */
  onSymmetryPlaneMoved(normal: [number, number, number], c: number): void;
  setBrushRadius(r: number): void;
  addBc(kind: BcKind): void;
  removeBc(id: string): void;
  setActiveBc(id: string | null): void;
  /** Rename a condition (display only — doesn't stale results). */
  setBcName(id: string, name: string): void;
  updateBcTris(id: string, tris: Uint32Array): void;
  /** Grow (+1) or shrink (−1) the active condition's surface selection by one
   *  ring of elements (triangle vertex adjacency). */
  resizeBcSelection(delta: 1 | -1): void;
  updateBcParams(
    id: string,
    params: Partial<
      Pick<
        Bc,
        | "force"
        | "pressure"
        | "stiffness"
        | "axes"
        | "disp"
        | "cylDof"
        | "forceMode"
        | "forceDir"
        | "forceMag"
        | "forceDirAuto"
        | "moment"
        | "momentMode"
        | "momentDir"
        | "momentMag"
        | "cyl"
        | "cylError"
        | "accel"
        | "accelMode"
        | "accelDir"
        | "accelMag"
        | "massGrams"
        | "point"
        | "behavior"
      >
    >
  ): void;
  /** Toggle a single global axis of a displacement support. */
  toggleBcAxis(id: string, axis: 0 | 1 | 2): void;
  /** Toggle one local DOF of a cylindrical support (0 = radial, 1 = tangential,
   *  2 = axial) between fixed and free. */
  toggleBcCylDof(id: string, dof: 0 | 1 | 2): void;
  /** Switch a force load between component and direction definition. */
  setForceMode(id: string, mode: ForceMode): void;
  /** Set the magnitude (N) of a direction-mode force. */
  setForceMag(id: string, mag: number): void;
  /** Set the (un-normalized) direction of a force; clears auto-tracking. */
  setForceDir(id: string, dir: [number, number, number]): void;
  /** Reverse a force's direction (clears auto-tracking). */
  flipForceDir(id: string): void;
  /** Snap a force's direction back to the selection's average normal. */
  resetForceDirToNormal(id: string): void;
  /** Set the (un-normalized) axis of a moment; keeps |M|, switches to direction. */
  setMomentDir(id: string, dir: [number, number, number]): void;
  /** Reverse a moment's axis (right-hand-rule sense). */
  flipMomentDir(id: string): void;
  /** Snap a moment's axis to the selection's average surface normal. */
  resetMomentDirToNormal(id: string): void;
  /** Switch an acceleration between component and direction definition. */
  setAccelMode(id: string, mode: ForceMode): void;
  /** Set the magnitude (mm/s²) of a direction-mode acceleration. */
  setAccelMag(id: string, mag: number): void;
  /** Set the (un-normalized) direction of an acceleration; keeps |a|. */
  setAccelDir(id: string, dir: [number, number, number]): void;
  /** Reverse an acceleration's direction. */
  flipAccelDir(id: string): void;
  /** Apply the "1 g ↓" preset (9810 mm/s² toward −Z), direction mode. */
  setAccelOneGDown(id: string): void;
  /** Set a point mass's value (grams). */
  setMassGrams(id: string, grams: number): void;
  /** Set a point mass's CG position (mm); the DRO owns the point after this. */
  setMassPoint(id: string, point: [number, number, number]): void;
  /** Snap a point mass's CG back to the selected patch's area-weighted centroid. */
  resetMassPointToCentroid(id: string): void;
  /** Scene → store: the pick-direction tool clicked a triangle (its normal). */
  applyPickedDir(normal: [number, number, number]): void;
  // load steps (FEA load cases) — see DESIGN §13. The data layer; the table UI
  // and the multi-step solve/optimize wiring land in later milestones.
  /** Append a new load step (all BCs active at base) and make it active. */
  addLoadStep(): void;
  /** Remove a load step; no-op when only one remains. */
  removeLoadStep(id: string): void;
  /** Rename a load step. */
  renameLoadStep(id: string, name: string): void;
  /** Select the load step being edited / shown. */
  setActiveLoadStep(id: string): void;
  /** Activate/deactivate a BC within a step (constraints + load inclusion). */
  setStepBcActive(stepId: string, bcId: string, active: boolean): void;
  /** Set a step's per-BC force vector (force BCs). */
  setStepForce(stepId: string, bcId: string, force: [number, number, number]): void;
  /** Aim a step's force along the selection's average normal (magnitude kept). */
  aimStepForceAlongNormal(stepId: string, bcId: string): void;
  /** Set a step's per-BC pressure (pressure BCs). */
  setStepPressure(stepId: string, bcId: string, pressure: number): void;
  /** Set a step's per-BC moment vector (moment BCs). */
  setStepMoment(stepId: string, bcId: string, moment: [number, number, number]): void;
  /** Aim a step's moment axis along the selection's average normal (|M| kept). */
  aimStepMomentAlongNormal(stepId: string, bcId: string): void;
  /** Set a step's per-BC acceleration vector (accel BCs). */
  setStepAccel(stepId: string, bcId: string, accel: [number, number, number]): void;
  /** Include/exclude a step from the multi-load optimizer. */
  setStepIncludeOptimize(stepId: string, include: boolean): void;
  /** Set a step's weight in the weighted-sum optimizer objective. */
  setStepWeight(stepId: string, weight: number): void;
  setMaterial(m: Material): void;
  updateMaterial(index: number, m: Material): void;
  addMaterial(process?: "fdm" | "isotropic"): void;
  removeMaterial(index: number): void;
  resetMaterials(): void;
  /** Copy a material into a new editable entry ("<name> (copy)"). */
  duplicateMaterial(index: number): void;
  /** Material manager modal (list + detail + stress–strain charts). */
  openMaterialsManager(open: boolean): void;
  // ---- infill property library (DESIGN §24) ----
  openPropsManager(open: boolean): void;
  /** Switch the set driving solves — a physics edit: results go stale. */
  setActivePropertySet(id: string): void;
  /** Duplicate-to-edit (§24.1 dec. 6): copy any set into a user-owned one. */
  duplicatePropertySet(id: string): void;
  /** Edit a USER set (built-in/imported are read-only). Physics fields on the
   *  active set mark results stale; renames don't. */
  updatePropertySet(
    id: string,
    patch: Partial<
      Pick<InfillPropertySet, "name" | "pattern" | "curve" | "ratios" | "calibratedBand" | "provenance">
    >
  ): void;
  /** Remove a non-built-in, non-active set. */
  deletePropertySet(id: string): void;
  /** Merge a .filaprops payload into the library; returns the notice text. */
  importPropertySets(text: string): string;
  openSettings(open: boolean): void;
  openLoadSteps(open: boolean): void;
  openImprint(open: boolean): void;
  /** Show the support popup unless the user suppressed it (7-day window). */
  maybeShowSupport(): void;
  /** Close the support popup; when `dontShowAgain`, suppress it for 7 days. */
  closeSupport(dontShowAgain: boolean): void;
  setResolution(r: ResolutionKey | "custom"): void;
  setCustomH(v: number): void;
  setBudget(v: number): void;
  setPattern(p: PatternKey): void;
  setPerimeters(v: number): void;
  setLineWidth(v: number): void;
  setTopBottomLayers(v: number): void;
  setLayerHeight(v: number): void;
  setPrintInfill(v: number): void;
  setSnapVoxel(on: boolean): void;
  setCompositeSkin(on: boolean): void;
  setAnisotropicInfill(on: boolean): void;
  setAnalyzeMode(m: "printed" | "solid" | "buildsim"): void;
  setAnalysisType(t: "static" | "modal"): void;
  setModalModeCount(n: number): void;
  setFreeFree(on: boolean): void;
  setAppMode(m: "optimize" | "buildsim"): void;
  setBuildState(s: "released" | "bonded"): void | Promise<void>;
  setBuildBedTemp(v: number): void;
  setBuildChamberTemp(v: number): void;
  setMeshDensity(on: boolean): void;
  setStrainView(on: boolean): Promise<void>;
  setStrainLayer(layer: number): Promise<void>;
  setSmoothStress(on: boolean): void;
  setLayerShear(on: boolean): void;
  /** Flip between smooth and discrete (banded) result contours. */
  toggleBandedContour(): void;
  /** Set the discrete band count (turns banding on); clamped to MIN..MAX. */
  setBandCount(n: number): void;
  /** Scene → store: the section plane moved (three.js plane convention). */
  onSectionPlaneMoved(normal: [number, number, number], constant: number): void;
  setSmoothIters(v: number): void;
  setNBins(v: number): void;
  /** Minimum member size in mm; null restores auto (4× line width). */
  setMinMemberMm(v: number | null): void;
  setGoal(g: "budget" | "match" | "strength" | "frequency"): void;
  /** Strength goal: required SF_crit (clamped to a sane 1..9.5 band). */
  setSfTarget(v: number): void;
  setSfMeasure(m: "material" | "layer" | "both"): void;
  setOptMode(m: "graded" | "binary" | "solid"): void;
  setRetainBc(on: boolean): void;
  setSelfSupport(on: boolean): void;
  setOverhangDeg(deg: number): void;
  setSolidPattern(p: "rectilinear" | "concentric"): void;
  updateLevelSettings(p: Partial<LevelSettings>): void;
  setRegionVisible(index: number, on: boolean): void;
  /** Isosurface density: display cutaway in all modes, AND (Part Topo / binary)
   *  the export level — re-extracts the geometry and what later exports use. */
  setDensityThreshold(v: number): void;
  setExportSlicer(s: SlicerFlavor): void;
  setResultSurface(surface: ResultSurface): Promise<void>;
  consentDisclaimer(): void;
  setDisclaimerSkipped(on: boolean): void;
  setSampleSkipped(on: boolean): void;
  /** Open/close the unit-settings popover. */
  openUnits(open: boolean): void;
  /** Apply a whole preset (Metric / SI-mm / US-in / …). */
  setUnitPreset(presetId: string): void;
  /** Override a single quantity's display unit (per-quantity selection). */
  setUnit(kind: QuantityKind, unitId: string): void;
  setResultField(kind: string): Promise<void>;
  setLegendRange(min: number | null, max: number | null): void;
  setShowExtremes(on: boolean): void;
  toggleSection(): void;
  flipSection(): void;
  setSectionAxis(axis: "x" | "y" | "z"): void;
  setLogOpen(open: boolean): void;
  clearLog(): void;
  /** Append a line to the nerd log (e.g. a placed value callout from the viewer). */
  logNote(msg: string): void;
  /** Switch the Results view to a retained result (instant — engine-stashed). */
  selectResult(id: string): Promise<void>;
  // ---- DESIGN §27: local refinement ----
  /** Right-click landed on the result surface: offer "Refine here" at the
   *  cursor. Nothing is drawn and nothing moves until it is taken. */
  offerRefine(point: [number, number, number], screen: { x: number; y: number }): void;
  dismissRefineOffer(): void;
  /** Take the offer: drop the exaggeration to 0, open the card on that point
   *  and price its default box. Does NOT solve — the user sets the box first. */
  beginRefine(point: [number, number, number], screen: { x: number; y: number }): Promise<void>;
  /** Resize the box (slider / mouse wheel) or change the tier, and re-price. */
  setRefineBox(halfCells: number): Promise<void>;
  setRefineTier(tier: RefineTier): Promise<void>;
  /** Redraw the box on the part surface or on the sub grid's voxel hull. Free
   *  — the refinement is already solved, only the overlay is refetched. */
  setRefineSurface(surface: RefineSurface): Promise<void>;
  /** Pick how the stress is read (§27.6). Drops the current reading — the two
   *  modes are different conventions, not two views of one number. Ignored
   *  unless `surfaceRefinable`. */
  setRefineMode(mode: RefineMode): Promise<void>;
  /** Move the card (header drag). */
  setRefineCardPos(pos: { x: number; y: number }): void;
  /** Voxelize, drive and solve — the expensive part, behind its own button so
   *  the cost is always consented to. */
  runRefine(): Promise<void>;
  /** Drop the refinement, in the engine and in the viewport. */
  closeRefine(): void;
  /** Pin the legend's color range to the CURRENT step's data (the "fit"
   *  button) so stepping through load cases stays comparable. */
  fitLegend(): void;
  runCheck(): Promise<void>;
  runSolve(): Promise<void>;
  /** Validate Orientation (DESIGN §15): sweep the ±90° pitch/roll hemisphere
   *  of the active result kind (all load steps folded worst-case) for the
   *  min layer-adhesion SF per orientation. */
  runOrientationSweep(): Promise<void>;
  /** Select a heatmap pixel: rotate the displayed part to that build
   *  direction and recolor with its per-vertex layer SF (display-only). */
  selectOrientation(ip: number, ir: number): Promise<void>;
  /** Drop the orientation preview: restore pose + the active result field. */
  clearOrientationPreview(): void;
  /** Settings Optimizer (DESIGN §20): search uniform print settings for the
   *  lightest print that still clears `settingsSfTarget`. `full` backfills the
   *  whole 8 × 13 landscape instead of running the bisection driver. */
  runSettingsSweep(full?: boolean): Promise<void>;
  /** Write the winner's walls / shells / infill into the print settings and
   *  re-verify with the standard As-Printed solve (§20 dec. 1 / dec. 9). */
  applySettingsWinner(): Promise<void>;
  setSettingsSfTarget(v: number): void;
  /** Constrained modal analysis (Analyze tab): compute `modalModeCount` natural
   *  frequencies + mode shapes on the FIRST load case's supports, surfacing each
   *  mode as a switchable result-case. */
  runModal(): Promise<void>;
  runOptimize(): Promise<void>;
  downloadThreeMf(): Promise<void>;
  downloadStls(): Promise<void>;
  /** Solid topology mode: download the optimized shape as one STL. */
  downloadShape(): Promise<void>;
  /** Slicer project 3MF WITHOUT modifier volumes — the hand-off for the runs
   *  that have no modifier geometry: a plain as-printed analysis (the imported
   *  part, at the analyzed walls/shells/infill) and Part Topo (the optimized
   *  body, solid). Both land on the plate in the orientation that was analyzed. */
  downloadPositionedThreeMf(): Promise<void>;
  /** Number of discrete color steps for the color-3MF export (= filament
   *  slots), clamped to COLOR_STEPS_MIN..MAX. */
  colorSteps: number;
  setColorSteps(n: number): void;
  /** Export the active result field as a standalone color 3MF: `colorSteps`
   *  discrete Bambu/Orca filament bands across the active contour min/max, on
   *  the original undeformed mesh. Only meaningful in the results view. */
  downloadColorThreeMf(): Promise<void>;
  /** Save the whole project as a `.filasim` file. `includeResults` embeds the
   *  FEA displacement buffers (instant reopen) — off keeps the file small and
   *  restores the optimized design only. */
  saveProject(includeResults: boolean): Promise<void>;
  /** Open a `.filasim` project: restore model, settings, design, and results. */
  openProject(file: File): Promise<void>;
  setViewMode(mode: ViewMode): Promise<void>;
  /** §28.6: switch to the Mesh (voxel) view and paint the voxels that leave
   *  the flagged gaps unresolved red, framed in the view. */
  showGapVoxels(): Promise<void>;
  /** Close the thin-gap banner and drop its red voxels. */
  dismissGapAlert(): void;
  setWireframe(on: boolean): void;
  setSmoothShading(on: boolean): void;
  setFeatureEdges(on: boolean): void;
  setCadColors(on: boolean): void;
  setEdgeAngle(deg: number): void;
  setDeformScale(s: number): void;
  setAnimateDeformed(on: boolean): void;
  /** Stop the running solve/optimization at its next solver checkpoint. */
  cancelRun(): void;
  clearError(): void;
}

export interface LogLine {
  t: string;
  msg: string;
}

/** Dock data of the last as-printed Analyze solve. */
export interface PrintedSummary {
  massGrams: number;
  massSolidGrams: number;
  /** Cell layers modeling the skin — fractional with composite skin on. */
  skinLayers: number;
  /** The solve used the composite (blended) skin model. */
  compositeSkin: boolean;
  /** Print settings the solve used (the dock labels them honestly). */
  infillPct: number;
  pattern: PatternKey;
  perimeters: number;
  lineWidth: number;
  /** SF_crit — the CRITERION's minimum over the part (the same number the SF
   *  goal and the settings optimizer target, so the dock either confirms or
   *  refutes them). Null if the read failed. */
  minSf: number | null;
  /** Which strength limit produced the minimum: in-layer material (σᵥᴹ)
   *  or layer adhesion (σzz tension). */
  sfGoverns: "material" | "layer" | null;
  /** Stress-riser ratio at the binding cell: > ~1.6 means the number is
   *  sitting on a notch tip and will fall further as the mesh is refined. */
  sfRiser?: number | null;
}

/** One optimizer iteration for the nerd-log convergence charts. */
export interface OptIterSample {
  it: number;
  compliance: number;
  massFrac: number;
  meanInfill: number;
  change: number;
  meanChange: number;
  innerIters: number;
  innerRes: number;
}

let bcCounter = 0;
let stepCounter = 0;

/** Id of the BC created by the most recent `addBc` that still has NO surfaces
 *  assigned — the throwaway `dropUnassignedBc` cleans up. Module-level (nothing
 *  renders it) and safe across project loads, since BC ids are never reused. */
let pristineBcId: string | null = null;

/** Short kind labels for auto-generated BC names ("Force 1", "Fixed 2", …). */
const BC_KIND_NAME: Record<BcKind, string> = {
  fixed: "Fixed",
  frictionless: "Frictionless",
  displacement: "Displacement",
  cylindrical: "Cylindrical",
  elastic: "Elastic",
  force: "Force",
  pressure: "Pressure",
  bearing: "Bearing",
  moment: "Moment",
  accel: "Acceleration",
  mass: "Mass",
};

/** One g in canonical acceleration units (mm/s²) — the "1 g ↓" preset and the
 *  addBc default (DESIGN §16 dec. 2). Matches the engine's rounded convention. */
export const ONE_G_MMS2 = 9810;

/** Fresh load step with no overrides (every BC active at its base value). */
function makeLoadStep(name: string): LoadStep {
  return { id: `ls${++stepCounter}`, name, overrides: {}, includeInOptimize: true, weight: 1 };
}

/** Deep-copy a step's per-BC overrides (so a cloned step diverges freely). */
function cloneOverrides(ov: Record<string, LoadStepOverride>): Record<string, LoadStepOverride> {
  const out: Record<string, LoadStepOverride> = {};
  for (const [k, v] of Object.entries(ov)) {
    out[k] = {
      ...v,
      force: v.force ? ([...v.force] as [number, number, number]) : undefined,
      moment: v.moment ? ([...v.moment] as [number, number, number]) : undefined,
      accel: v.accel ? ([...v.accel] as [number, number, number]) : undefined,
    };
  }
  return out;
}

/** Immutably patch (or, with `patch === null`, drop) one BC's override in one
 *  step. Used by the per-step edit actions. */
function patchStepOverride(
  steps: LoadStep[],
  stepId: string,
  bcId: string,
  patch: Partial<LoadStepOverride> | null
): LoadStep[] {
  return steps.map((s) => {
    if (s.id !== stepId) return s;
    const overrides = { ...s.overrides };
    if (patch === null) delete overrides[bcId];
    else overrides[bcId] = { ...overrides[bcId], ...patch };
    return { ...s, overrides };
  });
}

let isoTimer: ReturnType<typeof setTimeout> | null = null;
let smoothTimer: ReturnType<typeof setTimeout> | null = null;
let meshCutTimer: ReturnType<typeof setTimeout> | null = null;
/** Last section plane reported by the scene (three.js convention:
 *  kept side is normal·p + constant ≥ 0). */
let lastSectionPlane: { normal: [number, number, number]; constant: number } | null = null;
/** Dev/testing escape hatch for the startup disclaimer (this browser only). */
const SKIP_DISCLAIMER_KEY = "sig-skip-disclaimer";

/** Support popup (CTA shown when a run starts) — suppressed for 7 days when the
 *  user ticks "Don't show this again". We store an EXPIRY timestamp: once it
 *  passes, the decision is invalidated and the popup returns. */
const SUPPORT_SUPPRESS_KEY = "filasim-support-suppress-until";
const SUPPORT_SUPPRESS_MS = 7 * 24 * 60 * 60 * 1000;

function supportSuppressed(): boolean {
  try {
    const until = Number(localStorage.getItem(SUPPORT_SUPPRESS_KEY));
    return Number.isFinite(until) && until > 0 && Date.now() < until;
  } catch {
    return false;
  }
}

function disclaimerSkippedInit(): boolean {
  try {
    return localStorage.getItem(SKIP_DISCLAIMER_KEY) === "1";
  } catch {
    return false;
  }
}

const SKIP_SAMPLE_KEY = "filasim-skip-sample";

function sampleSkippedInit(): boolean {
  try {
    return localStorage.getItem(SKIP_SAMPLE_KEY) === "1";
  } catch {
    return false;
  }
}

/** One-shot latch for the startup sample load — StrictMode double-mounts the
 *  boot effect in dev, and the async guards alone leave a fetch-race window. */
let sampleLoadRequested = false;

/** Owns the per-solution engine-session state (field caches, voxel-result
 *  geometry, residual poll). The `onVoxelResult` sink forwards to the scene at
 *  call time (sceneEvents is populated by the viewer on mount). */
const session = new EngineSession(
  (p, d, e, ed) => sceneEvents.onVoxelResult?.(p, d, e, ed),
  // Part Topo result active → the voxel hull is fetched masked to the
  // retained body. Read lazily at fetch time (useStore initializes later).
  () => resultIsSolidBody(useStore.getState())
);

/** Owns the result-field display pipeline: the four fetch/compute paths
 *  (envelope reduction, peel maps, displacement components, engine scalar
 *  fields), their staleness discipline, and the reduced-envelope cache.
 *  The store adapts it via `pushScalarField` below. */
const fieldServer = new FieldServer(session);

/** Push the active result field, sized for the active result surface
 *  ("u" = displacement coloring straight from the displacement arrays).
 *  Thin adapter over the FieldServer: the store stays the only zustand
 *  writer (`fieldRange`) and the only scene-event caller; the server picks
 *  the fetch path and drops results the user has navigated away from. */
function pushScalarField(set: SetState, get: () => AppState): Promise<void> {
  // Reaction view ⇄ exaggeration handshake (centralized here so every path
  // that moves `resultField` — the dropdown, solve resets, project restore —
  // keeps the pair consistent): entering "reaction" snapshots the deformation
  // exaggeration and drops it to 0 (arrows sit on the true geometry; the
  // control stays editable), leaving restores the snapshot.
  {
    const s = get();
    if (s.resultField === "reaction" && s.reactionPrevDeform === null) {
      set({ reactionPrevDeform: s.deformScale });
      s.setDeformScale(0);
    } else if (s.resultField !== "reaction" && s.reactionPrevDeform !== null) {
      const prev = s.reactionPrevDeform;
      set({ reactionPrevDeform: null });
      s.setDeformScale(prev);
    }
  }
  // §27.6: the surface reading is only defined under `surfaceResultBlockedReason`'s
  // three conditions, and two of them (the displayed field, the section plane)
  // can be changed from elsewhere while it is active. Fall back to the STL
  // surface rather than asking the engine for a field it cannot produce —
  // every route that changes either one funnels through here.
  {
    const s = get();
    if (s.resultSurface === "surface" && surfaceResultBlockedReason(s) !== null) {
      set({ resultSurface: "stl" });
      sceneEvents.onResultSurface?.("stl");
    }
  }
  return fieldServer.pushActiveField(
    () => {
      const s = get();
      return {
        activeResultId: s.activeResultId,
        resultField: s.resultField,
        resultSurface: s.resultSurface,
        results: s.results,
        sectionOn: s.sectionOn,
        resultIsSolid: resultIsSolidBody(s),
      };
    },
    {
      setFieldRange: (range) => set({ fieldRange: range }),
      scalarField: (values, flip, signed, range) =>
        sceneEvents.onScalarField?.(values, flip, signed, range),
      peelMap: (positions, values, max) => sceneEvents.onPeelMap?.(positions, values, max),
      dispComponent: (comp) => sceneEvents.onDispComponent?.(comp),
      sectionVolume: (data) => sceneEvents.onSectionVolume?.(data),
      reactionForces: (list) => {
        if (!list) {
          if (get().reactionForces) set({ reactionForces: null });
          sceneEvents.onReactionForces?.(null);
          return;
        }
        // The engine reports reactions index-aligned to the LAST `setBcs`
        // push — rebuild the same filtered array (`pushBcs`) to map each
        // entry back to its Bc for labels/colors/face tint.
        const pushed = effectiveBcs(get().bcs, activeStep(get())).filter((b) => !b.bodyOff);
        const items: ReactionDisplay[] = [];
        list.forEach((r, i) => {
          const bc = pushed[i];
          if (!r || !bc) return;
          items.push({
            bcId: bc.id,
            name: bc.name?.trim() || bc.kind,
            kind: bc.kind,
            tris: bc.tris,
            force: r.force,
            moment: r.moment,
            centroid: r.centroid,
          });
        });
        set({ reactionForces: items });
        sceneEvents.onReactionForces?.(items);
      },
      log: (msg) => appendLog(set, msg),
    }
  );
}

/** Min safety factor of the CURRENT (live) printed solution from BOTH limits
 *  (material σᵥᴹ and layer-adhesion σzz), and which governs. Pure read — no
 *  solve, nothing invalidated. When `cache` is set the two display fields are
 *  kept in the shared field cache (instant to view afterwards); the multi-step
 *  loop passes false so a non-displayed step's fields never shadow the
 *  displayed one. Null if the read fails.
 *
 *  This is the CRITERION (`criterion_sf`), not the raw minimum of the display
 *  field: the dock is where a user checks whether the print the optimizer just
 *  sized actually holds, so it has to be the very number the optimizer
 *  targeted. It used to be the raw surface min, which on a real part read ~30 %
 *  below the goal — "optimize for SF 2, validation says 1.6" (Stefan,
 *  2026-07-25). Same reduction everywhere, or the number means nothing. */
async function computeMinSf(
  cache: boolean
): Promise<{ minSf: number; governs: "layer" | "material"; riserRatio: number | null } | null> {
  try {
    if (cache) {
      const [sfm, sfz] = await Promise.all([
        engine.resultField("sfm"),
        engine.resultField("sfz"),
      ]);
      session.setField("sfm", "stl", sfm);
      session.setField("sfz", "stl", sfz);
    }
    const [m, z] = await Promise.all([
      engine.criterionSf("material"),
      engine.criterionSf("layer"),
    ]);
    const minSf = Math.min(m.sf, z.sf);
    if (Number.isFinite(minSf)) {
      const governs = z.sf < m.sf ? "layer" : "material";
      return { minSf, governs, riserRatio: (governs === "layer" ? z : m).riserRatio };
    }
  } catch {
    // result vanished mid-fetch, or nothing is solved
  }
  return null;
}

/** Min SF of each design an optimize run retains (optimized / equal-mass
 *  uniform / solid) for the dock's margin-of-safety comparison. Activates each
 *  stash in turn — a stash carries its OWN eps, so stress and allowable both
 *  scale with that design's densities — takes the WORST optimized load step,
 *  then restores the display-active result. Infill modes only: a Part Topo
 *  void cell has no meaningful per-cell safety factor. */
async function computeOptMinSf(set: SetState, get: () => AppState) {
  const st = get();
  if (!st.optSummary || st.optSummary.solid) return;
  const roster = st.results;
  const out: OptMinSf = { optimized: null, uniform: null, solid: null };
  const evalStash = async (id: string) => {
    await engine.activateResult(id);
    return computeMinSf(false);
  };
  try {
    for (const r of roster) {
      if (r.kind !== "optimized" || isEnvelope(r)) continue;
      const v = await evalStash(r.id);
      if (v && (!out.optimized || v.minSf < out.optimized.minSf)) out.optimized = v;
    }
    if (roster.some((r) => r.id === "uniform")) out.uniform = await evalStash("uniform");
    if (roster.some((r) => r.id === "solid")) out.solid = await evalStash("solid");
  } catch {
    // a stash vanished mid-run — show whatever was measured
  }
  // Put the display result's solution back: stress/SF field queries always
  // read the ACTIVE one, and the caches belonged to it.
  const active = roster.find((r) => r.id === get().activeResultId);
  if (active && !isEnvelope(active)) {
    try {
      await engine.activateResult(active.id);
    } catch {
      // keep whatever is live — the next selectResult re-activates anyway
    }
  }
  session.invalidateSolution();
  set({ optMinSf: out });
}

/** Fetch + cache both safety-factor fields and write the min (and which
 *  limit governs) into printedStats. Returns the minima for logging, or
 *  null when there is no printed result / it vanished mid-fetch. */
async function refreshMinSf(
  set: SetState,
  get: () => AppState
): Promise<{ minSf: number; governs: "layer" | "material" } | null> {
  if (!get().printedStats) return null;
  const sf = await computeMinSf(true);
  if (sf && get().printedStats) {
    set({
      printedStats: {
        ...get().printedStats!,
        minSf: sf.minSf,
        sfGoverns: sf.governs,
        sfRiser: sf.riserRatio,
      },
    });
    return sf;
  }
  // no printed result, or the field vanished mid-fetch: dock shows mass/deflection only
  return null;
}

/** Apply a rotation about the part's bbox center, then seat it on the build
 *  plate (z-min → 0) and re-center it over the plate origin in XY. Patches and
 *  BC selections survive (index-based); the grid and every result drop on both
 *  sides. */
async function transformModel(set: SetState, get: () => AppState, r: number[]) {
  const st = get();
  if (!st.model || st.busy) return;
  const b = st.model.bbox;
  const c = [(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2];
  const t = [
    c[0] - (r[0] * c[0] + r[1] * c[1] + r[2] * c[2]),
    c[1] - (r[3] * c[0] + r[4] * c[1] + r[5] * c[2]),
    c[2] - (r[6] * c[0] + r[7] * c[1] + r[8] * c[2]),
  ];
  try {
    let out = await engine.transform([...r, ...t]);
    // Remote-mass CG points are physical components bolted on, so they move WITH
    // the part (DESIGN §16 dec. 8) — unlike load DIRECTIONS (force/accel), which
    // stay world-fixed. BC tri selections are index-based and survive on their
    // own; only these coordinate points need the same transform applied here.
    // (Accel vectors are deliberately left untouched.)
    const xformPoint = (p: [number, number, number]): [number, number, number] => [
      r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + t[0],
      r[3] * p[0] + r[4] * p[1] + r[5] * p[2] + t[1],
      r[6] * p[0] + r[7] * p[1] + r[8] * p[2] + t[2],
    ];
    // Seat on the plate (z-min → 0) and re-center the XY footprint over the
    // plate origin, so a rotate / place-on-face never drifts the part off the
    // build grid.
    const cx = (out.bbox[0] + out.bbox[3]) / 2;
    const cy = (out.bbox[1] + out.bbox[4]) / 2;
    const dz = out.bbox[2];
    let seat: [number, number, number] = [0, 0, 0];
    if (Math.abs(cx) > 1e-6 || Math.abs(cy) > 1e-6 || Math.abs(dz) > 1e-6) {
      out = await engine.transform([1, 0, 0, 0, 1, 0, 0, 0, 1, -cx, -cy, -dz]);
      seat = [-cx, -cy, -dz];
    }
    const movePoint = (p: [number, number, number]): [number, number, number] => {
      const q = xformPoint(p);
      return [q[0] + seat[0], q[1] + seat[1], q[2] + seat[2]];
    };
    const bbox = out.bbox as LoadedModel["bbox"];
    // A cached cylinder fit (bearing load, cylindrical support) is in WORLD
    // coordinates, so it moves with the part like a mass CG. The engine always
    // re-fits from the mesh at assembly, so this only keeps the glyph and the
    // ⌀/axis readout on the bore — but a stale axis drawn across the part is
    // exactly the kind of thing that reads as a bug. `r` here is a rotation or a
    // uniform scale, so its column norm is the radius factor.
    const rScale = Math.hypot(r[0], r[3], r[6]) || 1;
    const bcs = get().bcs.map((b) => {
      if (b.kind === "mass" && b.point) return { ...b, point: movePoint(b.point) };
      if (b.cyl?.ok) {
        return {
          ...b,
          cyl: {
            ...b.cyl,
            axis: transformDir([...r, ...t], b.cyl.axis),
            point: movePoint(b.cyl.point),
            radius: b.cyl.radius * rScale,
          },
        };
      }
      return b;
    });
    // Keep the STEP analytic frame in lockstep: world = seat ∘ (r,t) ∘ old.
    const si = get().stepInfo;
    const stepInfo = si
      ? {
          ...si,
          toWorld: composeTransform(
            [1, 0, 0, 0, 1, 0, 0, 0, 1, ...seat],
            composeTransform([...r, ...t], si.toWorld)
          ),
        }
      : si;
    // The assembly cache's reference frame follows the same pose — inactive
    // bodies must reappear assembly-relative to the moved part.
    if (assemblyCache) {
      assemblyCache.toWorld = composeTransform(
        [1, 0, 0, 0, 1, 0, 0, 0, 1, ...seat],
        composeTransform([...r, ...t], assemblyCache.toWorld)
      );
    }
    set({ model: { ...get().model!, positions: out.positions, bbox }, bcs, stepInfo });
    invalidateResults(set, get);
    invalidateGrid(set, get);
    sceneEvents.onModelTransformed?.(out.positions, bbox);
    void pushEdgeTopology(get); // edges follow the part into the new pose
    pushBcGlyphs(get); // re-place the mass sphere/spider at the moved CG
    // The symmetry plane keeps its world position; re-center it on the
    // moved part so it doesn't strand outside.
    if (get().symOn) get().centerSymmetry();
  } catch (e) {
    set({ error: e instanceof Error ? e.message : String(e) });
  }
}

/** Push the symmetry plane to the viewport. Visible only while it's being
 *  edited: checkbox on, Optimize step active, nothing running (the scene
 *  additionally hides it in result views). */
function pushSymmetry(get: () => AppState) {
  const s = get();
  const enabled = s.symOn && s.activeStep === 5 && !s.busy;
  sceneEvents.onSymmetry?.(enabled, s.symNormal, s.symC);
}

/** Short human label of the symmetry plane for logs and the panel. */
export function symLabel(normal: [number, number, number], c: number): string {
  const axes: ["X" | "Y" | "Z", number][] = [
    ["X", normal[0]],
    ["Y", normal[1]],
    ["Z", normal[2]],
  ];
  const major = axes.find(([, v]) => Math.abs(v) > 0.9999);
  if (major) return `⊥${major[0]} @ ${formatQ(c * Math.sign(major[1]), "length")}`;
  return `tilted (n = ${normal.map((v) => v.toFixed(2)).join(", ")})`;
}

const MAX_LOG_LINES = 800;

function logTime(): string {
  return new Date().toLocaleTimeString([], { hour12: false });
}

type SetState = (p: Partial<AppState> | ((s: AppState) => Partial<AppState>)) => void;

function appendLog(set: SetState, msg: string) {
  set((s) => ({
    logLines: [...s.logLines.slice(-(MAX_LOG_LINES - 1)), { t: logTime(), msg }],
  }));
}

/** DESIGN §28.6 dec. 19: after a solve, say where the analysis grid has fewer
 *  than three voxels across a gap INSIDE a body: the global model does not
 *  resolve it, so stresses near it read low. Gaps BETWEEN bodies only go to
 *  the log: that is how an assembly fuses into one part, which is wanted.
 *  Display-only — a scan that fails never blocks a result. */
async function reportThinGaps(set: SetState, get: () => AppState): Promise<void> {
  // A new grid or solution: whatever was flagged or painted before is stale.
  sceneEvents.onGapCells?.(null, 0);
  set({ gapAlert: null, gapShown: null });
  let g: GapReport;
  try {
    g = await engine.gapReport();
  } catch {
    return;
  }
  if (g.flagged && g.widthMm !== null && g.at && g.resolvingH !== null) {
    set({ gapAlert: g });
    appendLog(
      set,
      `  thin gap: ${g.inBodyArea.toFixed(1)} mm² of wall under 3 voxels across inside a body ` +
        `(narrowest ${g.widthMm.toFixed(2)} mm = ${(g.cellsAcross ?? 0).toFixed(1)} voxels, ` +
        `${Math.round((100 * g.inBodyBridgedArea) / Math.max(g.inBodyArea, 1e-12))} % bridged) — ` +
        `voxel ≤ ${g.resolvingH.toFixed(2)} mm resolves it`
    );
  }
  if (g.betweenArea > 0) {
    appendLog(
      set,
      `  bodies: bonded across ${g.betweenBridgedArea.toFixed(0)} mm² of narrow gaps; ` +
        `${(g.betweenArea - g.betweenBridgedArea).toFixed(0)} mm² of narrow gaps stay open at this voxel size`
    );
  }
  if (g.ms > 0) appendLog(set, `  thin-gap scan: ${g.sites.toLocaleString()} sites in ${(g.ms / 1000).toFixed(2)} s`);
}

/** Run the meshStep import worker on STEP bytes, narrating progress through
 *  the busy chip (which shows Stop while `importingStep`). The worker
 *  transfers its argument, so the caller's `bytes` are passed as a copy and
 *  stay usable for `engine.loadMesh` afterwards. Rejects with "cancelled" on
 *  Stop. */
async function importStepWithProgress(
  bytes: ArrayBuffer,
  set: SetState,
  opts?: StepTessOpts,
  cached?: ArrayBuffer
): Promise<StepMeshPayload> {
  set({ busy: "Reading CAD geometry…", importingStep: true });
  try {
    return await stepImporter.import(
      bytes.slice(0),
      (phase, done, total) => {
        if (phase === "tessellate") {
          const pct = total > 0 ? Math.round((100 * done) / total) : 0;
          set({ busy: `Tessellating CAD faces… ${pct}%` });
        } else if (phase === "finalize") {
          set({ busy: "Finalizing mesh…" });
        }
      },
      opts,
      cached
    );
  } finally {
    set({ importingStep: false });
  }
}

/** Push the viewport edge topology for the CURRENT pose. STEP models get
 *  their exact CAD border segments (import frame × toWorld) + shading-group
 *  face ids; STL/3MF get the ORIGINAL conforming soup fetched from the
 *  engine — the display refinement is non-conforming (T-junctions), so edge
 *  detection must never run on the working mesh. */
async function pushEdgeTopology(get: () => AppState) {
  const si = get().stepInfo;
  if (si) {
    sceneEvents.onCadEdges?.(
      si.featureEdges.length > 0 ? transformPoints(si.toWorld, si.featureEdges) : null,
      si.cadPatchIds
    );
    sceneEvents.onOriginalMesh?.(null);
    return;
  }
  sceneEvents.onCadEdges?.(null, null);
  if (!get().model) {
    sceneEvents.onOriginalMesh?.(null);
    return;
  }
  try {
    sceneEvents.onOriginalMesh?.(await engine.originalPositions());
  } catch {
    // model swapped mid-fetch — the next load pushes fresh topology
  }
}

/** Log the analysis grid when it (re)builds — entry of check/solve/optimize. */
async function logGridInfo(set: SetState) {
  try {
    const info = await engine.voxelInfo();
    const prev = useStore.getState().voxelInfo;
    if (
      !prev ||
      prev.nx !== info.nx ||
      prev.ny !== info.ny ||
      prev.nz !== info.nz ||
      prev.solid !== info.solid
    ) {
      appendLog(
        set,
        `Voxel grid ${info.nx}×${info.ny}×${info.nz} @ h=${info.h.toFixed(2)} mm — ` +
          `${info.solid.toLocaleString()} voxels`
      );
    }
    set({ voxelInfo: info });
  } catch {
    // grid not buildable yet — the caller surfaces the real error
  }
}

/** Busy-chip text for an optimize-pipeline phase push (the otherwise-silent
 *  stages between/after the SIMP iterations — without these the chip freezes
 *  on "Optimizing…" while the engine verifies, solves baselines and extracts
 *  regions, and users read the quiet stretch as a hang). */
function optPhaseText(p: OptPhase, solid: boolean): string {
  const what = solid ? "shape" : "infill";
  switch (p.phase) {
    case "assemble":
      return "Setting up loads & supports…";
    case "reference":
      return "Solving uniform reference model (stiffness target)…";
    case "preflight":
      return "Pre-flight: solving with everything at the density cap (feasibility)…";
    case "sf_eval":
      return "Evaluating safety-factor criterion…";
    case "optimize_pass":
      return (p.passes ?? 1) > 1
        ? `Optimizing ${what} — pass ${p.pass}/${p.passes}, first iteration…`
        : `Optimizing ${what} — first iteration…`;
    case "binning":
      return solid ? "Thresholding the optimized shape…" : "Grouping densities into infill levels…";
    case "verify":
      return "Verifying the optimized design (re-solve)…";
    case "uniform":
      return "Solving uniform-infill baseline for comparison…";
    case "solid_ref":
      return "Solving solid-material baseline for comparison…";
    case "stress":
      return "Recovering stress fields…";
    case "regions":
      return solid ? "Extracting the optimized body…" : "Extracting infill regions…";
    case "smoothing":
      return "Smoothing region surfaces…";
    case "finalize":
      return "Preparing result views…";
  }
}

function fieldUnit(kind: string): string {
  if (kind.startsWith("sf")) return "×"; // marker labels show a plain factor
  if (kind === "peel" || kind === "peelshear") return "MPa"; // build-sim bed traction
  return RESULT_FIELDS.find((f) => f.value === kind)?.unit ?? "";
}

/** Events the 3D scene listens to (kept out of React rendering). */
export interface SceneEvents {
  onModelLoaded?: (m: LoadedModel) => void;
  onPatchIdsChanged?: (patchIds: Uint32Array) => void;
  onBcsChanged?: (bcs: Bc[], activeBcId: string | null, inactive?: Set<string>) => void;
  onAnimateMode?: (mode: { t: number[]; r: number[]; center: number[] } | null) => void;
  onDisplacements?: (disp: Float32Array | null, stats: { maxDisplacement: number } | null) => void;
  onVertexDensity?: (density: Float32Array | null) => void;
  onRegions?: (regions: OptRegion[] | null) => void;
  /** Result is a Part Topo body (solid): hide the original envelope hull in the
   *  result views and render the body opaque. */
  onResultSolid?: (solid: boolean) => void;
  /** Snapshot the current view to a square PNG for the 3MF plate thumbnail. */
  captureThumbnail?: () => Uint8Array | null;
  onViewState?: (mode: ViewMode, deformScale: number) => void;
  onVoxelMesh?: (
    hull: Float32Array | null,
    edges: Float32Array | null,
    density?: Float32Array | null
  ) => void;
  /** §28.6: the critical voxels (centres, cell size) painted red in the Mesh
   *  view and framed; null clears them. */
  onGapCells?: (centers: Float32Array | null, h: number) => void;
  /** Build-sim live preview: faint full-hull ghost (deactivated voxels). */
  onBuildGhost?: (positions: Float32Array | null) => void;
  /** Build-sim live preview: growing deformed active hull (printed voxels),
   *  jet-colored by normalised |u| (`mags`). */
  onBuildActive?: (positions: Float32Array | null, mags?: Float32Array | null) => void;
  /** Build-sim bed-peel heatmap on the plate (flat soup + per-vertex value,
   *  jet-normalised to `max`). null clears it. */
  onPeelMap?: (
    positions: Float32Array | null,
    values: Float32Array | null,
    max: number
  ) => void;
  /** Same part, new pose (orientation tools): swap positions in place. */
  onModelTransformed?: (positions: Float32Array, bbox: LoadedModel["bbox"]) => void;
  /** Symmetry plane state for the viewport: enabled + plane n·p = c. */
  onSymmetry?: (enabled: boolean, normal: [number, number, number], c: number) => void;
  /** Color mesh-view cells by element density. */
  onMeshDensity?: (on: boolean) => void;
  /** Force the density ramp on mesh cells (inherent-strain layer view). */
  onMeshFieldColor?: (on: boolean) => void;
  /** Toggle the triangle-mesh wireframe overlay on the model. */
  onWireframe?: (on: boolean) => void;
  /** Toggle crease-aware smooth shading. */
  onSmoothShading?: (on: boolean) => void;
  /** Toggle the feature-edge overlay. */
  onFeatureEdges?: (on: boolean) => void;
  /** Per-triangle CAD base colors (linear RGB, 3/tri) or null for plain grey. */
  onCadColors?: (triColors: Float32Array | null) => void;
  /** Component-list hover: tint an assembly body's triangles (null clears). */
  onBodyHighlight?: (tris: Uint32Array | null) => void;
  /** Deferred component suppression: display tris to hide WITHOUT an engine
   *  rebuild (collapsed to zero area in the viewport). Null shows all. */
  onHiddenBodies?: (tris: Uint32Array | null) => void;
  /** Hover ghost of SUPPRESSED components (their triangles are collapsed or
   *  absent in the display mesh): a world-pose soup rendered as a translucent
   *  amber overlay. Null clears. */
  onBodyGhost?: (positions: Float32Array | null) => void;
  /** Exact CAD topology for the viewport (STEP): world-space border segments
   *  + per-triangle CAD face ids (shading groups). Nulls = STL dihedral. */
  onCadEdges?: (segments: Float32Array | null, faceOfTri: Uint32Array | null) => void;
  /** STL/3MF: the ORIGINAL (pre-refinement, conforming) soup in the current
   *  pose — the mesh viewport edge detection runs on. */
  onOriginalMesh?: (positions: Float32Array | null) => void;
  /** STL feature-edge / shading-crease dihedral threshold (degrees). */
  onEdgeAngle?: (deg: number) => void;
  /** Voxel-true section active: the scene must NOT plane-clip the voxel
   *  group (the cut already lives in the geometry) and hides its cap. */
  onVoxelCutActive?: (on: boolean) => void;
  onAnimateDeformed?: (on: boolean) => void;
  /** Modal result active: animate the mode shape as a symmetric ± swing
   *  (vibration) rather than the one-sided 0 → max deflection loop. */
  onModalAnim?: (on: boolean) => void;
  /** Live optimization skeleton or density-threshold cutaway mesh,
   *  optionally colored by a per-vertex density scalar. */
  onOptShape?: (
    positions: Float32Array | null,
    indices: Uint32Array | null,
    density?: Float32Array | null
  ) => void;
  onRegionVisibility?: (visible: boolean[]) => void;
  /** Stress/strain scalars for the deformed view (null = |u| colors).
   *  flip inverts the colormap (safety factor: red = critical LOW);
   *  signed centers the color scale on 0 (signed von Mises: ±tension);
   *  range widens the auto color scale (interior extremes — legend, surface
   *  and section cap share one honest scale). */
  onScalarField?: (
    values: Float32Array | null,
    flip?: boolean,
    signed?: boolean,
    range?: { min: number; max: number }
  ) => void;
  /** Volumetric section payload for the capped section view (null clears —
   *  the cap falls back to its plain cut color). */
  onSectionVolume?: (data: SectionVolume | null) => void;
  /** Reaction-forces result view: per-support resultant arrows + callouts on
   *  the (undeformed) part, support faces tinted in their kind colors. Null
   *  clears the view (any other result field). */
  onReactionForces?: (items: ReactionDisplay[] | null) => void;
  /** Color the deformed view by a displacement quantity: -1 = |u| magnitude,
   *  0/1/2 = signed X/Y/Z component (computed from the displacement buffer). */
  onDispComponent?: (comp: number) => void;
  /** Voxel-hull result geometry: hull soup + exact nodal displacements,
   *  cell-edge segments + their displacements (nulls clear it). */
  onVoxelResult?: (
    positions: Float32Array | null,
    displacements: Float32Array | null,
    edges: Float32Array | null,
    edgeDisplacements: Float32Array | null
  ) => void;
  /** Which surface the deformed view shows: smooth STL or analysis voxels. */
  onResultSurface?: (surface: ResultSurface) => void;
  /** User override of the color-scale range (nulls = auto). */
  onLegendRange?: (min: number | null, max: number | null) => void;
  /** Min/max location markers; unit drives the label formatting. */
  onShowExtremes?: (on: boolean, unit: string) => void;
  /** Display unit changed — re-format imperative overlays (pinned callouts). */
  onUnitsChanged?: () => void;
  /** Smooth vs discrete (banded) result contours, and the band count. */
  onBandedContour?: (on: boolean, count: number) => void;
  // Section plane controls.
  onSectionState?: (on: boolean) => void;
  onSectionFlip?: () => void;
  onSectionAxis?: (axis: "x" | "y" | "z") => void;
  /** Display-only orientation preview (DESIGN §15): rotate the part so the
   *  given layer normal (part frame) points up; null restores the true pose. */
  onOrientationPreview?: (dir: [number, number, number] | null) => void;
  /** DESIGN §27 — the local-refinement box outline (nulls clear). `nested`:
   *  the §28 nested box the overlay is read on; the outer box then draws
   *  dashed, as the box that was solved only to drive it. */
  onRefineBox?: (
    lo: [number, number, number] | null,
    hi?: [number, number, number],
    nested?: { lo: [number, number, number]; hi: [number, number, number] }
  ) => void;
  /** DESIGN §27 — the refined box drawn in place (null clears). */
  onRefineHull?: (data: RefineOverlay | null) => void;
  /** DESIGN §27 — install/remove the right-click "Refine here" pick handler.
   *  Installed only while a refinable result is live, so brush/erase modes,
   *  setup views and non-stress fields never see it. */
  onRefinePickHandler?: (
    fn:
      | ((p: { point: [number, number, number]; clientX: number; clientY: number }) => void)
      | null
  ) => void;
}

export const sceneEvents: SceneEvents = {};

// ---- DESIGN §27: local refinement helpers ----

/** Which quantity a refinement headlines for a given display field. Mirrors
 *  `normalize_refine_kind` in the engine — the two must agree or the card would
 *  label the wrong number. */
export function refineHeadlineKind(field: string): "s1" | "vm" | "sf" {
  if (/^sf/.test(field)) return "sf";
  if (field === "vm" || field === "svm") return "vm";
  return "s1";
}

/** May the live result be refined (§27 dec. 1)? As-printed and Solid only,
 *  and only while a stress or safety-factor field is displayed — an optimized
 *  or uniform result carries a density field that is a solve OUTPUT, and Part
 *  Topo masks its shape; modal and build-sim are out of scope entirely.
 *  The envelope pseudo-step has no single driver, so it is excluded too
 *  (§27 dec. 10 — the UI offers a one-click switch to the governing step). */
export function refinableResult(s: AppState): boolean {
  const e = s.results.find((r) => r.id === s.activeResultId);
  if (!e || isEnvelope(e)) return false;
  if (e.kind !== "asprinted" && e.kind !== "solid") return false;
  if (resultStale(e, s.resultEpochs)) return false;
  return /^(s1|s2|s3|vm|svm|sxx|syy|szz|sxy|syz|szx|sf)/.test(s.resultField);
}

/** Fields that HAVE a surface-shell analogue (§27.6). A displacement or a
 *  density is not a traction-free surface stress state, and the greyed criterion
 *  fields (`sfx`/`sfmx`/`sfzx`) are a cell-SCORED quantity by construction. */
const SURFACE_FIELD_RE = /^(s1|s2|s3|vm|svm|sxx|syy|szz|sxy|syz|szx|sf|sfm|sfz)$/;

/** May the whole-model SURFACE reading be shown right now (§27.6)? Returns the
 *  reason it may not, or `null` when it may — one predicate so the chip, the
 *  setter and the auto-drop below cannot drift apart.
 *
 *  Three conditions, each from the physics rather than from taste:
 *  1. a STEP import — the tessellation IS the element mesh;
 *  2. a stress or safety-factor field — see `SURFACE_FIELD_RE`;
 *  3. no section plane — the closure is `σ·n = 0`, which holds on an outer
 *     surface and is false on a cut face, where it reads ~0.35× the truth. */
export function surfaceResultBlockedReason(s: AppState): string | null {
  if (s.stepInfo === null) {
    return "Needs a STEP import. On a mesh file this reading depends on how the file was triangulated, and no check of the triangles can tell when it is right. For stress analysis, import the part as STEP.";
  }
  if (!SURFACE_FIELD_RE.test(s.resultField)) {
    return "Only stress and safety-factor fields have a surface reading.";
  }
  if (s.sectionOn) {
    return "Not available while a section is cutting — the reading assumes a traction-free outer surface, which a cut face is not.";
  }
  if (resultIsSolidBody(s)) {
    return "The optimized Part Topo body has no CAD surface to read.";
  }
  return null;
}

/** May the SURFACE-SHELL modes be offered (§27.6)?
 *
 *  Only on a STEP import. The reading is a constant-strain triangle on the
 *  part's own tessellation, so the tessellation IS the element mesh: a coarse or
 *  sliver-ridden STL would be differentiated as faithfully as a good one and
 *  would report the mesher's noise as stress. meshStep tessellates from the
 *  exact CAD surface with a controlled sag, which is the precondition the mode
 *  needs and the reason it is gated rather than merely warned about.
 *
 *  (`surfshell` still drops slivers and reports the edge-length distribution —
 *  the gate is the first line of defence, not the only one.)
 *
 *  DESIGN §29 tested opening it to STL (conditioned elements + a quality gate
 *  on Q1–Q5): no gate exists. The peak depends on the element mesh itself, so
 *  well-shaped STL meshes still read 5–65 points apart. The gate stays, and
 *  the UI recommends STEP for stress analysis instead. */
export function surfaceRefinable(s: AppState): boolean {
  return s.stepInfo !== null;
}

/** Why the surface modes are unavailable — shown in place of the picker rather
 *  than leaving a dead control with no explanation. */
export function surfaceRefineBlockedReason(s: AppState): string | null {
  if (surfaceRefinable(s)) return null;
  return "Surface reading needs a STEP import. On a mesh file it depends on how the file was triangulated, and no check of the triangles can tell when it is right. For stress analysis, import the part as STEP.";
}

/** The print structure the walls-resolved run rebuilds — null for a Solid
 *  result, where both material modes coincide and one solve runs. */
function refinePrintedOpts(s: AppState): PrintedOptions | null {
  const e = s.results.find((r) => r.id === s.activeResultId);
  if (!e || e.kind !== "asprinted") return null;
  const curve = s.curves[s.pattern];
  return {
    infillPct: s.printInfill,
    exponent: curve.exponent,
    coeff: curve.coeff,
    perimeters: s.perimeters,
    lineWidth: s.lineWidth,
    topBottomLayers: s.topBottomLayers,
    layerHeight: s.layerHeight,
    anisotropic: s.anisotropicInfill,
    tiRatios: activeTiRatios(s),
  };
}

/** Fetch the box's overlay, falling back to the voxel hull when the part
 *  surface has nothing inside the box — a refinement around an INTERIOR
 *  concentration is a perfectly good refinement, it just has no skin to paint.
 *  Returns the surface actually drawn. */
async function fetchRefineOverlay(
  field: string,
  surface: RefineSurface
): Promise<{ data: RefineOverlay; surface: RefineSurface; range: [number, number] | null }> {
  let data: RefineOverlay;
  let drawn: RefineSurface = surface;
  if (surface === "stl") {
    try {
      data = await engine.refineOverlay(field, "stl");
    } catch {
      data = await engine.refineOverlay(field, "voxel");
      drawn = "voxel";
    }
  } else {
    data = await engine.refineOverlay(field, "voxel");
  }
  let lo = Infinity;
  let hi = -Infinity;
  for (const v of data.values) {
    if (!Number.isFinite(v)) continue; // NaN = a cell the reading excludes
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  return { data, surface: drawn, range: lo <= hi ? [lo, hi] : null };
}

/** The one number a refinement headlines, whichever mode produced it.
 *
 *  A SURFACE reading supersedes the cell reading when both are present: it is
 *  the one the user asked for by picking the mode, and putting two different
 *  conventions on screen with equal weight is how a reader ends up quoting
 *  whichever is larger. The cell reading stays available underneath, labelled. */
export function refineHeadline(
  result: RefineResult | null,
  field: string
): { value: number; global: number; deltaPct: number; fromShell: boolean } | null {
  const kind = refineHeadlineKind(field);
  const sh = result?.shell?.fields.find((x) => x.kind === kind);
  if (sh) return { value: sh.value, global: sh.global, deltaPct: sh.deltaPct, fromShell: true };
  // §28: a Solid voxel box is headlined by A1eq.
  const d = result?.deep?.fields.find((x) => x.kind === kind);
  if (d) return { value: d.value, global: d.global, deltaPct: d.deltaPct, fromShell: false };
  const f = result?.fields.find((x) => x.kind === kind);
  if (f) return { value: f.value, global: f.global, deltaPct: f.deltaPct, fromShell: false };
  return null;
}

/** Stretch the drawn range to contain the number the card reports, so "fit to
 *  the box" produces a scale the headline actually sits on. They differ by the
 *  nodal averaging: the card reports a CELL extreme over the scored set, the
 *  picture shows that field averaged to the nodes and interpolated at the
 *  surface, which always shaves the peak. Without this the legend tops out
 *  BELOW the reported number and nothing on screen is saturated — which reads
 *  as the two disagreeing when they are the same field. */
function widenToReported(
  range: [number, number] | null,
  result: RefineResult | null,
  field: string
): [number, number] | null {
  const f = refineHeadline(result, field);
  if (!f || !Number.isFinite(f.value)) return range;
  // §28 dec. 6: an under-resolved deep reading is an interval; the scale must
  // hold both ends of what the card says to quote.
  const iv = result?.deep?.fields.find((x) => x.kind === refineHeadlineKind(field))?.interval ?? null;
  const lo = Math.min(f.value, iv ? iv[0] : f.value);
  const hi = Math.max(f.value, iv ? iv[1] : f.value);
  if (!range) return [lo, hi];
  return [Math.min(range[0], lo), Math.max(range[1], hi)];
}

/** Pin the legend's CRITICAL end to the box: the top to its max on a stress
 *  field, the bottom to its min on a safety factor (the red end there). The
 *  other end stays as the user had it. Still one scale for both surfaces
 *  (§27 dec. 15) — only its end moves, so the box's peak saturates instead of
 *  sitting somewhere mid-scale under a hotter spot elsewhere on the part. */
function pinRefineLegend(
  set: (p: Partial<AppState>) => void,
  get: () => AppState,
  range: [number, number] | null,
  field: string
): void {
  restoreRefineLegend(set, get);
  if (!range) return;
  const s = get();
  const sf = refineHeadlineKind(field) === "sf";
  let min = sf ? range[0] : s.legendMin;
  let max = sf ? s.legendMax : range[1];
  // A user bound on the other end that would invert the scale goes back to auto.
  if (min !== null && max !== null && !(max > min)) {
    if (sf) max = null;
    else min = null;
  }
  set({ refineLegend: { prev: [s.legendMin, s.legendMax], applied: [min, max] }, legendMin: min, legendMax: max });
  sceneEvents.onLegendRange?.(min, max);
}

/** Hand the legend back as it was before `pinRefineLegend` — only if it is
 *  still what was pinned. A manual edit or the fit button is the user's own
 *  choice, and a result/field switch has already reset it for the new plot. */
function restoreRefineLegend(set: (p: Partial<AppState>) => void, get: () => AppState): void {
  const s = get();
  const rl = s.refineLegend;
  if (!rl) return;
  set({ refineLegend: null });
  if (s.legendMin === rl.applied[0] && s.legendMax === rl.applied[1]) {
    set({ legendMin: rl.prev[0], legendMax: rl.prev[1] });
    sceneEvents.onLegendRange?.(rl.prev[0], rl.prev[1]);
  }
}

/** DESIGN §28 dec. 8–9: before a Solid voxel probe on a STEP import, have
 *  meshStep re-tessellate the curved CAD faces the box touches so their facets
 *  are no longer than the box cell, and hand that surface to the engine for
 *  the box. Returns the card's facet note. Never throws: any failure leaves the
 *  engine on the imported facets and says why. */
async function prepareRefineSurface(
  set: (p: Partial<AppState>) => void,
  get: () => AppState,
  r: RefineUi
): Promise<NonNullable<RefineDeep["facets"]>> {
  const si = get().stepInfo;
  if (!si) return { skipped: "mesh import: there is no CAD surface to re-tessellate" };
  if (!meshstepSupportsFaceOverrides(si.meshstepVersion)) {
    return { skipped: `meshStep ${si.meshstepVersion} cannot re-tessellate single faces (needs 0.1.2)` };
  }
  if (assemblyCache) return { skipped: "multi-body STEP: per-face re-tessellation is not supported yet" };
  try {
    const t0 = performance.now();
    const req = await engine.refineRetess(r.at, r.halfCells, r.tier, si.opts.normalDeviation, si.opts.maxEdge);
    if (req.length === 0) return { faces: 0, triangles: 0, ms: 0 };
    const bytes = await engine.stepSource();
    if (!bytes) return { skipped: "the STEP source is not available in this session" };
    const overrides: Record<number, StepFaceOverride> = {};
    for (const o of req) {
      const entity = si.faceEntityIds[o.face];
      if (entity === undefined) continue;
      overrides[entity] = { normalDeviation: o.normalDev, maxEdge: Math.min(o.maxEdge, si.opts.maxEdge) };
    }
    const now = get().refine;
    if (now) set({ refine: { ...now, stage: `Re-tessellating ${req.length} CAD face${req.length === 1 ? "" : "s"}…` } });
    const p = await stepImporter.import(bytes.buffer as ArrayBuffer, undefined, si.opts, undefined, overrides);
    // The import's dense face ids follow first appearance, which a different
    // tessellation can reorder: map through the entity ids to the ORIGINAL
    // import's dense numbering, the one the engine's faces carry.
    const denseOf = new Map<number, number>();
    si.faceEntityIds.forEach((entity, dense) => denseOf.set(entity, dense));
    const face = new Uint32Array(p.faceOfTri.length);
    for (let t = 0; t < face.length; t++) {
      const d = denseOf.get(p.faceEntityIds[p.faceOfTri[t]]);
      if (d === undefined) return { skipped: "the re-tessellation produced a face the import does not have" };
      face[t] = d;
    }
    const positions = isIdentityTransform(si.toWorld) ? p.positions : transformPoints(si.toWorld, p.positions);
    const ntri = face.length;
    await engine.setRefineSurface(positions, p.indices, face);
    return { faces: req.length, triangles: ntri, ms: performance.now() - t0 };
  } catch (err) {
    return { skipped: `re-tessellation failed: ${err instanceof Error ? err.message : String(err)}` };
  }
}

/** Re-price the box and redraw its outline. Free — no voxelization, no solve —
 *  so it can run on every slider tick. */
async function priceRefineBox(
  set: (p: Partial<AppState>) => void,
  get: () => AppState
): Promise<void> {
  const r = get().refine;
  if (!r) return;
  try {
    const plan = await engine.refinePlan(r.at, r.halfCells, r.tier, REFINE_CELL_CAP);
    const now = get().refine;
    if (!now || now.at !== r.at || now.halfCells !== r.halfCells || now.tier !== r.tier) return;
    set({ refine: { ...now, plan, error: null } });
    sceneEvents.onRefineBox?.(plan.lo, plan.hi);
  } catch (err) {
    const now = get().refine;
    if (now) {
      set({
        refine: { ...now, plan: null, error: err instanceof Error ? err.message : String(err) },
      });
    }
    sceneEvents.onRefineBox?.(null);
  }
}

/** Resolve the BCs the solver should see for one load step (DESIGN §13):
 *  drop BCs deactivated in the step and apply its per-step force / pressure
 *  overrides. With an empty override map (the default single step) this returns
 *  the base BCs unchanged — so the single-case solve is byte-identical. */
export function effectiveBcs(bcs: Bc[], step: LoadStep | undefined): Bc[] {
  if (!step) return bcs;
  const out: Bc[] = [];
  for (const b of bcs) {
    const ov = step.overrides[b.id];
    if (!ov) {
      out.push(b);
      continue;
    }
    if (ov.active === false) continue; // deactivated in this step
    if (
      ov.force === undefined &&
      ov.pressure === undefined &&
      ov.moment === undefined &&
      ov.accel === undefined
    ) {
      out.push(b);
      continue;
    }
    out.push({
      ...b,
      force: ov.force ?? b.force,
      pressure: ov.pressure ?? b.pressure,
      moment: ov.moment ?? b.moment,
      accel: ov.accel ?? b.accel,
    });
  }
  return out;
}

/** The load step currently being edited / solved. */
function activeStep(s: AppState): LoadStep | undefined {
  return s.loadSteps.find((ls) => ls.id === s.activeLoadStepId);
}

/** Does a step carry an ACTIVE acceleration entity? Self-weight then makes it a
 *  design-dependent load, so it is excluded from the optimizer in milestone 2
 *  (DESIGN §16 build item 2 INTERIM — the optimizer gains accel in milestone 3). */
export function stepHasAccel(bcs: Bc[], step: LoadStep | undefined): boolean {
  return effectiveBcs(bcs, step).some((b) => b.kind === "accel");
}

/** BCs as the active step sees them, for the 3D glyphs + surface tint: per-step
 *  force / pressure values applied so the viewport reflects the case you're on.
 *  Deactivated BCs keep their values too — the viewport draws them TRANSLUCENT
 *  (see `inactiveBcIds`) rather than hiding them. Single step (empty overrides)
 *  → returns the base BCs unchanged. */
function sceneBcs(bcs: Bc[], step: LoadStep | undefined): Bc[] {
  if (!step) return bcs;
  return bcs.map((b) => {
    const ov = step.overrides[b.id];
    if (!ov) return b;
    return {
      ...b,
      force: ov.force ?? b.force,
      pressure: ov.pressure ?? b.pressure,
      moment: ov.moment ?? b.moment,
      accel: ov.accel ?? b.accel,
    };
  });
}

/** Ids of BCs deactivated in the active step — drawn translucent in the viewport. */
function inactiveBcIds(step: LoadStep | undefined): Set<string> {
  const set = new Set<string>();
  if (step) {
    for (const [id, ov] of Object.entries(step.overrides)) {
      if (ov.active === false) set.add(id);
    }
  }
  return set;
}

/** Push the active step's BC glyphs to the viewport. */
function pushBcGlyphs(get: () => AppState, activeBcId?: string | null) {
  const id = activeBcId === undefined ? get().activeBcId : activeBcId;
  const step = activeStep(get());
  sceneEvents.onBcsChanged?.(sceneBcs(get().bcs, step), id, inactiveBcIds(step));
}

async function pushBcs(get: () => AppState) {
  // BCs paused on a hidden assembly body carry no triangles — the engine
  // treats an empty selection as an error at solve, so they never push.
  await engine.setBcs(effectiveBcs(get().bcs, activeStep(get())).filter((b) => !b.bodyOff));
}

// ---- assembly component list (multi-body activate / deactivate) ----

/** One row of the component list. */
export interface AssemblyBody {
  name: string;
  active: boolean;
  /** STEP open-shell body — voxelization of it is untrustworthy. */
  open: boolean;
  /** SOURCE-mesh triangle count (import tris / STL facets). */
  triCount: number;
}

interface AssemblyCacheStep {
  /** Full import mesh, IMPORT frame (copies — loadMesh transfers the originals). */
  positions: Float32Array;
  indices: Uint32Array;
  faceOfTri: Uint32Array; // dense
  solidOfTri: Uint32Array; // dense
  solidEntityIds: Uint32Array;
  bytes: ArrayBuffer; // original STEP file (each reload transfers a copy)
  faceColorIdx: Int32Array | null;
  palette: [number, number, number][] | null;
  openSolids: number[];
}

/** Everything a body toggle needs to rebuild the engine mesh. The engine has
 *  no exclusion API and drops per-solid info after load, so the FULL source
 *  model is cached here and each toggle reloads a JS-side-filtered mesh.
 *  Kept OUTSIDE the zustand state — multi-MB typed arrays have no business
 *  in React re-render diffs. */
interface AssemblyCache {
  kind: "step" | "mesh";
  /** Original file name (extension decides the reload path's parser). */
  name: string;
  step: AssemblyCacheStep | null;
  /** STL/3MF only: full source soup in the REFERENCE pose (the pose when the
   *  cache was built); `toWorld` composes reference → current world so later
   *  rebuilds place inactive bodies assembly-relative to the moved part. */
  origSoup: Float32Array | null;
  toWorld: number[];
  /** Body label per FULL source tri (STEP: dense solid id; STL: connected
   *  component in first-tri order). */
  bodyOfSrc: Uint32Array;
  bodyCount: number;
  activeMask: boolean[];
  /** Current DISPLAY tri → FULL source tri (the engine's working soup is a
   *  parent-contiguous refinement of what was loaded — recovered per load). */
  srcOfDisp: Uint32Array;
}

let assemblyCache: AssemblyCache | null = null;

/** Filter the cached STEP import arrays to the active solids. Returns the
 *  kept FULL source tri ids (in order) and fresh transfer-safe arrays. */
function filterStepTris(step: AssemblyCacheStep, mask: boolean[]) {
  const keep: number[] = [];
  for (let i = 0; i < step.solidOfTri.length; i++) if (mask[step.solidOfTri[i]]) keep.push(i);
  const fi = new Uint32Array(keep.length * 3);
  const ff = new Uint32Array(keep.length);
  const fs = new Uint32Array(keep.length);
  keep.forEach((t, j) => {
    fi[3 * j] = step.indices[3 * t];
    fi[3 * j + 1] = step.indices[3 * t + 1];
    fi[3 * j + 2] = step.indices[3 * t + 2];
    ff[j] = step.faceOfTri[t];
    fs[j] = step.solidOfTri[t];
  });
  return { keep, fi, ff, fs };
}

/** Rebuild the display→source map for the CURRENT engine mesh from the
 *  engine's own refinement parent map (exact — the old geometric walk broke
 *  on refined meshes and mislabeled most of the model). `keep` maps filtered
 *  source index → full source id (null = identity). */
async function rebuildSrcOfDisp(keep: number[] | null): Promise<Uint32Array> {
  const parents = await engine.refinementParents();
  if (!keep) return parents;
  const out = new Uint32Array(parents.length);
  for (let t = 0; t < parents.length; t++) out[t] = keep[parents[t]];
  return out;
}

/** Dense CAD face id → dense solid id (every BREP face belongs to exactly
 *  one solid). Lazily built per import. */
const faceToSolidCache = new WeakMap<AssemblyCacheStep, Uint32Array>();
function faceToSolidOf(step: AssemblyCacheStep): Uint32Array {
  const hit = faceToSolidCache.get(step);
  if (hit) return hit;
  let maxFace = 0;
  for (const f of step.faceOfTri) if (f > maxFace) maxFace = f;
  const out = new Uint32Array(maxFace + 1);
  for (let i = 0; i < step.faceOfTri.length; i++) out[step.faceOfTri[i]] = step.solidOfTri[i];
  faceToSolidCache.set(step, out);
  return out;
}

/** Visit every DISPLAY tri with its dense body id. STEP models map through
 *  the CAD-face segmentation (display tri → face → solid) — EXACT under any
 *  display refinement. The display→source centroid walk is the mesh-model
 *  fallback only: on big refined imports it can stall and mislabel most of
 *  the model (a body hover then lit up the whole assembly). */
function forEachDisplayBody(
  cache: AssemblyCache,
  get: () => AppState,
  fn: (t: number, body: number) => void
) {
  const si = get().stepInfo;
  if (cache.kind === "step" && si) {
    const f2s = faceToSolidOf(cache.step!);
    const cad = si.cadPatchIds;
    for (let t = 0; t < cad.length; t++) fn(t, f2s[cad[t]]);
    return;
  }
  for (let t = 0; t < cache.srcOfDisp.length; t++) fn(t, cache.bodyOfSrc[cache.srcOfDisp[t]]);
}

/** World-pose triangle soup of the given bodies from the CACHED source
 *  geometry — the hover ghost for suppressed components, whose triangles are
 *  collapsed (pending) or absent (applied) in the display mesh. */
function bodyGhostSoup(
  cache: AssemblyCache,
  get: () => AppState,
  ids: Set<number>
): Float32Array | null {
  let soup: Float32Array;
  let toWorld: number[];
  if (cache.kind === "step") {
    const st = cache.step!;
    const idx: number[] = [];
    for (let t = 0; t < st.solidOfTri.length; t++) if (ids.has(st.solidOfTri[t])) idx.push(t);
    if (idx.length === 0) return null;
    soup = new Float32Array(idx.length * 9);
    idx.forEach((t, j) => {
      for (let v = 0; v < 3; v++) {
        const i = st.indices[3 * t + v];
        soup.set(st.positions.subarray(3 * i, 3 * i + 3), 9 * j + 3 * v);
      }
    });
    toWorld = get().stepInfo?.toWorld ?? cache.toWorld;
  } else {
    const src = cache.origSoup!;
    const idx: number[] = [];
    for (let i = 0; i < cache.bodyOfSrc.length; i++) if (ids.has(cache.bodyOfSrc[i])) idx.push(i);
    if (idx.length === 0) return null;
    soup = new Float32Array(idx.length * 9);
    idx.forEach((t, j) => soup.set(src.subarray(9 * t, 9 * t + 9), 9 * j));
    toWorld = cache.toWorld;
  }
  return isIdentityTransform(toWorld) ? soup : transformPoints(toWorld, soup);
}

/** DISPLAY tris of every body that is INACTIVE in `mask` — the set the
 *  viewport collapses while a suppression is pending (deferred rebuild). */
function hiddenDisplayTris(
  cache: AssemblyCache,
  get: () => AppState,
  mask: boolean[]
): Uint32Array | null {
  const out: number[] = [];
  forEachDisplayBody(cache, get, (t, body) => {
    if (!mask[body]) out.push(t);
  });
  return out.length ? Uint32Array.from(out) : null;
}

/** Push the viewport state of a PENDING (not yet applied) component mask:
 *  collapse the suppressed bodies' display tris and filter their feature
 *  edges out of the overlay — all without touching the engine. A body
 *  pending UN-suppression only returns visually once the rebuild runs (its
 *  triangles aren't in the display mesh yet). */
async function pushPendingHide(get: () => AppState) {
  const cache = assemblyCache;
  if (!cache) return;
  const mask = get().bodies.map((b) => b.active);
  sceneEvents.onHiddenBodies?.(hiddenDisplayTris(cache, get, mask));
  const anyHidden = mask.some((a) => !a);
  const si = get().stepInfo;
  if (si && cache.kind === "step") {
    let segs = si.featureEdges;
    if (anyHidden && segs.length > 0) {
      // Segment → face → solid: precomputed labels, no geometry matching.
      const f2s = faceToSolidOf(cache.step!);
      const segF = si.featureEdgeFaces;
      const keep: number[] = [];
      for (let s = 0; s < segF.length; s++) if (mask[f2s[segF[s]]]) keep.push(s);
      const f = new Float32Array(keep.length * 6);
      keep.forEach((s, j) => f.set(si.featureEdges.subarray(6 * s, 6 * s + 6), 6 * j));
      segs = f;
    }
    sceneEvents.onCadEdges?.(
      segs.length > 0 ? transformPoints(si.toWorld, segs) : null,
      si.cadPatchIds
    );
    return;
  }
  if (cache.kind === "mesh") {
    // STL/3MF: the dihedral edge overlay runs on the original soup — refetch
    // it and drop the suppressed bodies' triangles.
    try {
      const src = await engine.originalPositions();
      // Soup tri j ↔ full source id: the engine holds the APPLIED active set.
      const applied: number[] = [];
      for (let i = 0; i < cache.bodyOfSrc.length; i++) {
        if (cache.activeMask[cache.bodyOfSrc[i]]) applied.push(i);
      }
      let soup = src;
      if (anyHidden && applied.length * 9 === src.length) {
        const keep: number[] = [];
        for (let j = 0; j < applied.length; j++) {
          if (mask[cache.bodyOfSrc[applied[j]]]) keep.push(j);
        }
        soup = new Float32Array(keep.length * 9);
        keep.forEach((j, k) => soup.set(src.subarray(9 * j, 9 * j + 9), 9 * k));
      }
      sceneEvents.onOriginalMesh?.(soup);
    } catch {
      // model swapped mid-fetch — the next load pushes fresh topology
    }
  }
}

/** Build the assembly cache + component rows for a freshly loaded model.
 *  Single-body models clear the cache (nothing to toggle). Runs AFTER the
 *  load path finished all transforms — the walk needs the current pose. */
async function initAssembly(
  set: SetState,
  get: () => AppState,
  src:
    | {
        kind: "step";
        name: string;
        step: AssemblyCacheStep;
        names: (string | null)[];
        tree?: AssemblyTreeNode | null;
        mask?: boolean[];
      }
    | { kind: "mesh"; name: string }
): Promise<void> {
  const model = get().model;
  if (!model) return;
  try {
    if (src.kind === "step") {
      const bodyCount = src.step.solidEntityIds.length;
      if (bodyCount < 2) {
        assemblyCache = null;
        set({ bodies: [], bodyTree: null, bodiesPending: false });
        return;
      }
      const mask = src.mask ?? new Array(bodyCount).fill(true);
      const keep = mask.every(Boolean) ? null : filterStepTris(src.step, mask).keep;
      const counts = new Array<number>(bodyCount).fill(0);
      for (const s of src.step.solidOfTri) counts[s]++;
      const open = new Set(src.step.openSolids);
      assemblyCache = {
        kind: "step",
        name: src.name,
        step: src.step,
        origSoup: null,
        toWorld: get().stepInfo?.toWorld.slice() ?? IDENTITY_TRANSFORM.slice(),
        bodyOfSrc: src.step.solidOfTri,
        bodyCount,
        activeMask: mask,
        srcOfDisp: await rebuildSrcOfDisp(keep),
      };
      // The hierarchy is only worth a tree view when it actually groups
      // something — a lone root with flat bodies renders as the plain list.
      const tree = src.tree && src.tree.children.length > 0 ? src.tree : null;
      set({
        bodies: mask.map((active, i) => ({
          name: src.names[i]?.trim() || `Body ${i + 1}`,
          active,
          open: open.has(i),
          triCount: counts[i],
        })),
        bodyTree: tree,
        bodiesPending: false,
      });
    } else {
      const soup = await engine.originalPositions();
      const { bodyOfTri, count } = connectedBodies(soup);
      if (count < 2) {
        assemblyCache = null;
        set({ bodies: [], bodyTree: null, bodiesPending: false });
        return;
      }
      const counts = new Array<number>(count).fill(0);
      for (const b of bodyOfTri) counts[b]++;
      assemblyCache = {
        kind: "mesh",
        name: src.name,
        step: null,
        origSoup: soup,
        toWorld: IDENTITY_TRANSFORM.slice(),
        bodyOfSrc: bodyOfTri,
        bodyCount: count,
        activeMask: new Array(count).fill(true),
        srcOfDisp: await rebuildSrcOfDisp(null),
      };
      set({
        bodies: counts.map((triCount, i) => ({
          name: `Body ${i + 1}`,
          active: true,
          open: false,
          triCount,
        })),
        bodyTree: null,
        bodiesPending: false,
      });
    }
    if (get().bodies.length > 1) {
      set({
        notice:
          [
            get().notice,
            "Multiple bodies found — the Components list (step 1) picks which are analyzed.",
          ]
            .filter(Boolean)
            .join(" ") || null,
      });
    }
  } catch (e) {
    // The list is an aid, not a load blocker — a failed body scan just means
    // no component list for this model.
    assemblyCache = null;
    set({ bodies: [], bodyTree: null, bodiesPending: false });
    appendLog(set, `Component scan failed: ${e instanceof Error ? e.message : String(e)}`);
  }
}

/** Reload the engine with the given active-body mask: filter the cached
 *  source model, reload, re-seat on the plate, remap BC selections through
 *  source-tri identity (pausing those on hidden bodies), and invalidate
 *  everything grid/result-shaped. The viewport keeps the current pose. */
async function applyActiveSet(set: SetState, get: () => AppState, mask: boolean[]) {
  const cache = assemblyCache;
  if (!cache || get().busy) return;
  set({ busy: "Rebuilding active part set…", error: null, notice: null });
  try {
    // 1. Current BC selections → FULL source-tri identity (survives reloads).
    const bcsSrc = get().bcs.map((bc) => {
      if (bc.kind === "accel") return { bc, src: null as Uint32Array | null };
      if (bc.bodyOff && bc.origTris) return { bc, src: bc.origTris };
      const ids = new Set<number>();
      for (const t of bc.tris) if (t < cache.srcOfDisp.length) ids.add(cache.srcOfDisp[t]);
      return { bc, src: Uint32Array.from(ids) };
    });
    // 2. Filter + reload.
    const cleanName = cache.name.replace(/\.(stl|3mf|step|stp)$/i, "");
    let keep: number[];
    let reply: LoadedModelData;
    let filteredStep: { fi: Uint32Array; ff: Uint32Array } | null = null;
    if (cache.kind === "step") {
      const st = cache.step!;
      const f = filterStepTris(st, mask);
      keep = f.keep;
      filteredStep = { fi: f.fi, ff: f.ff };
      reply = await engine.loadMesh(
        st.positions.slice(),
        f.fi.slice(),
        f.ff.slice(),
        f.fs,
        st.bytes.slice(0),
        cleanName
      );
      // Import frame → the part's current world pose.
      const toWorld = get().stepInfo?.toWorld ?? IDENTITY_TRANSFORM;
      if (!isIdentityTransform(toWorld)) {
        const out = await engine.transform(toWorld);
        reply = { ...reply, positions: out.positions, bbox: out.bbox as LoadedModel["bbox"] };
      }
    } else {
      keep = [];
      for (let i = 0; i < cache.bodyOfSrc.length; i++) if (mask[cache.bodyOfSrc[i]]) keep.push(i);
      const world = isIdentityTransform(cache.toWorld)
        ? cache.origSoup!
        : transformPoints(cache.toWorld, cache.origSoup!);
      const bytes = buildBinaryStl(world, keep);
      reply = await engine.load(bytes, `${cleanName}.stl`);
    }
    // 3. Re-seat the active set on the build plate (mirrors every import).
    const cx = (reply.bbox[0] + reply.bbox[3]) / 2;
    const cy = (reply.bbox[1] + reply.bbox[4]) / 2;
    const dz = reply.bbox[2];
    let seat: [number, number, number] = [0, 0, 0];
    if (Math.abs(cx) > 1e-6 || Math.abs(cy) > 1e-6 || Math.abs(dz) > 1e-6) {
      const out = await engine.transform([1, 0, 0, 0, 1, 0, 0, 0, 1, -cx, -cy, -dz]);
      reply = { ...reply, positions: out.positions, bbox: out.bbox as LoadedModel["bbox"] };
      seat = [-cx, -cy, -dz];
    }
    const seatM = [1, 0, 0, 0, 1, 0, 0, 0, 1, ...seat];
    cache.toWorld = composeTransform(seatM, cache.toWorld);
    cache.activeMask = mask;
    // 4. Re-push the session's physics/grid/display settings (a fresh Model
    //    starts at engine defaults — mirror loadFile).
    const m = get().material;
    await engine.setMaterial(m.e0, m.nu, m.density, m.strength, m.strengthZ, m.shearStrengthZ);
    await pushResolution(get);
    await engine.setSnapWall(
      get().snapVoxel && !isIsotropic(m) ? get().perimeters * get().lineWidth : 0
    );
    await engine.setCompositeSkin(get().compositeSkin);
    await engine.setSmoothStress(get().smoothStress);
    await engine.setMaterialStress(get().materialStress);
      await engine.setSurfaceRecovery(get().surfaceRecovery);
    await engine.setLayerShear(get().layerShear);
    // 5. Segmentation source: the reply's patches are the load default (CAD
    //    faces for STEP, engine crease default otherwise) — restore the
    //    session's choice.
    let patchIds = reply.patchIds;
    let patchCount = reply.patchCount;
    const cadPatchIds = cache.kind === "step" ? reply.patchIds.slice() : null;
    if (get().segSource === "angle") {
      const p = await engine.resegment(get().segAngle);
      patchIds = p.patchIds;
      patchCount = p.patchCount;
    }
    const model: LoadedModel = {
      positions: reply.positions,
      patchIds,
      patchCount,
      triCount: reply.triCount,
      bbox: reply.bbox as LoadedModel["bbox"],
      hasCadFaces: reply.hasCadFaces,
    };
    // 6. Fresh display→source map for the filtered mesh.
    cache.srcOfDisp = await rebuildSrcOfDisp(keep);
    const dispOfSrc = new Map<number, number[]>();
    for (let t = 0; t < cache.srcOfDisp.length; t++) {
      const s = cache.srcOfDisp[t];
      let list = dispOfSrc.get(s);
      if (!list) {
        list = [];
        dispOfSrc.set(s, list);
      }
      list.push(t);
    }
    // 7. Remap BCs; selections whose body went hidden pause (kept in source
    //    ids), returning selections un-pause. Seat moves CG/cylinder points
    //    like every other pose change.
    let paused = 0;
    const movePt = (p: [number, number, number]): [number, number, number] => [
      p[0] + seat[0],
      p[1] + seat[1],
      p[2] + seat[2],
    ];
    const bcs: Bc[] = bcsSrc.map(({ bc, src }) => {
      let next: Bc = { ...bc };
      if (src && (bc.tris.length > 0 || bc.origTris)) {
        const tris: number[] = [];
        for (const s of src) {
          const list = dispOfSrc.get(s);
          if (list) tris.push(...list);
        }
        if (tris.length === 0 && src.length > 0) {
          if (!bc.bodyOff) paused++;
          next = { ...next, tris: new Uint32Array(0), bodyOff: true, origTris: src };
        } else {
          next = {
            ...next,
            tris: Uint32Array.from(tris.sort((a, b) => a - b)),
            bodyOff: undefined,
            origTris: undefined,
          };
        }
      }
      if (next.kind === "mass" && next.point) next = { ...next, point: movePt(next.point) };
      if (next.cyl?.ok) {
        next = { ...next, cyl: { ...next.cyl, point: movePt(next.cyl.point) } };
      }
      return next;
    });
    // 8. STEP provenance follows the filtered mesh: fresh CAD segmentation,
    //    filtered feature edges (import frame), re-baked colors; the durable
    //    face-entity table is unchanged (dense ids pass through the filter).
    let stepInfo = get().stepInfo;
    if (stepInfo && cache.kind === "step" && cadPatchIds && filteredStep) {
      const st = cache.step!;
      const fe = computeFeatureEdges(st.positions, filteredStep.fi, filteredStep.ff);
      stepInfo = {
        ...stepInfo,
        cadPatchIds,
        toWorld: composeTransform(seatM, stepInfo.toWorld),
        cadTriColors: cadTriangleColors(cadPatchIds, st.faceColorIdx, st.palette),
        featureEdges: fe.segments,
        featureEdgeFaces: fe.segFace,
      };
    }
    const rows = get().bodies.map((b, i) => ({ ...b, active: mask[i] }));
    const activeCount = mask.filter(Boolean).length;
    const openActive =
      cache.kind === "step" && cache.step!.openSolids.some((d) => mask[d]);
    set({
      model,
      stepInfo,
      bcs,
      bodies: rows,
      bodiesPending: false,
      busy: null,
      notice:
        [
          reply.bodyCount > 1
            ? activeCount > 1
              ? `The ${activeCount} active bodies don't all touch — separate bodies only fuse where gaps are smaller than the voxel size.`
              : "The active body has disconnected parts — they only fuse where gaps are smaller than the voxel size."
            : null,
          openActive
            ? "An active body is an open (sheet) body — filaSim needs closed solids, check the part carefully."
            : null,
          paused > 0
            ? `${paused} condition${paused > 1 ? "s" : ""} sit on hidden bodies — paused until those bodies return.`
            : null,
        ]
          .filter(Boolean)
          .join(" ") || null,
    });
    // 9. Everything downstream of the mesh is stale.
    invalidateResults(set, get);
    invalidateGrid(set, get);
    sceneEvents.onBodyHighlight?.(null);
    sceneEvents.onBodyGhost?.(null);
    sceneEvents.onModelLoaded?.(model);
    sceneEvents.onCadColors?.(get().cadColors ? (stepInfo?.cadTriColors ?? null) : null);
    void pushEdgeTopology(get);
    pushBcGlyphs(get);
    if (get().symOn) get().centerSymmetry();
    await pushBcs(get);
    appendLog(
      set,
      `Active parts: ${activeCount}/${cache.bodyCount} — ${model.triCount.toLocaleString()} display triangles`
    );
  } catch (e) {
    set({ busy: null, error: e instanceof Error ? e.message : String(e) });
  }
}

/** Throw away a just-created condition that never got any surfaces when the
 *  user turns to a different one (`nextId`; null when adding a new BC). Adding
 *  "Fixed", then realising "Elastic" was the better choice, used to leave an
 *  empty support behind — invisible until it surfaced much later as a solve
 *  error about a BC with no elements. Only the BC from the latest `addBc` is
 *  eligible (see `pristineBcId`), so clearing the selection of an established,
 *  configured condition never deletes it. */
function dropUnassignedBc(set: SetState, get: () => AppState, nextId: string | null) {
  const id = pristineBcId;
  if (!id || id === nextId) return;
  pristineBcId = null;
  const bc = get().bcs.find((b) => b.id === id);
  if (!bc || bc.tris.length > 0) return;
  set({
    bcs: get().bcs.filter((b) => b.id !== id),
    activeBcId: get().activeBcId === id ? null : get().activeBcId,
    // Drop any per-step overrides that referenced it (as removeBc does).
    loadSteps: get().loadSteps.map((s) =>
      id in s.overrides
        ? {
            ...s,
            overrides: Object.fromEntries(
              Object.entries(s.overrides).filter(([k]) => k !== id)
            ),
          }
        : s
    ),
  });
  appendLog(set, `Discarded “${bc.name ?? id}” — no surfaces were assigned to it`);
  // A param edit (e.g. typing a magnitude before picking faces) can already
  // have pushed the empty BC to the engine — resync.
  void pushBcs(get);
}


/** After a per-step override edit: if it touched the ACTIVE step, re-sync the
 *  engine (live RBM check + next solve) and stale any standing result. Edits to
 *  a non-active step are invisible to the solver until that step is selected. */
function syncIfActiveStep(
  set: (p: Partial<AppState>) => void,
  get: () => AppState,
  stepId: string
) {
  if (stepId !== get().activeLoadStepId) return;
  markResultsStale(set, get, "loads");
  void pushBcs(get);
  pushBcGlyphs(get);
}

/** Vertex-key → incident-triangle map for the triangle soup (9 floats/tri).
 *  Coincident vertices in an imported mesh are bitwise-identical copies of the
 *  same source vertex, so exact float keys are the right join. Cached per
 *  positions array — rebuilding on every grow/shrink click would cost ~100 ms
 *  on large meshes. */
const vertTriCache = new WeakMap<Float32Array, Map<string, number[]>>();
function vertexTriMap(positions: Float32Array): Map<string, number[]> {
  let map = vertTriCache.get(positions);
  if (map) return map;
  map = new Map();
  const triCount = positions.length / 9;
  for (let t = 0; t < triCount; t++) {
    for (let k = 0; k < 3; k++) {
      const o = 9 * t + 3 * k;
      const key = `${positions[o]}|${positions[o + 1]}|${positions[o + 2]}`;
      const list = map.get(key);
      if (list) list.push(t);
      else map.set(key, [t]);
    }
  }
  vertTriCache.set(positions, map);
  return map;
}

/** Selection grown by one element ring: every triangle sharing at least one
 *  vertex with the current selection joins it. */
function growSelection(positions: Float32Array, tris: Uint32Array): Uint32Array {
  const map = vertexTriMap(positions);
  const next = new Set<number>(tris as unknown as number[]);
  for (const t of tris) {
    for (let k = 0; k < 3; k++) {
      const o = 9 * t + 3 * k;
      const near = map.get(`${positions[o]}|${positions[o + 1]}|${positions[o + 2]}`);
      if (near) for (const n of near) next.add(n);
    }
  }
  return Uint32Array.from(next).sort();
}

/** Selection shrunk by one element ring: selected triangles touching (sharing
 *  a vertex with) any unselected triangle are dropped — the inverse of
 *  growSelection's ring. */
function shrinkSelection(positions: Float32Array, tris: Uint32Array): Uint32Array {
  const map = vertexTriMap(positions);
  const sel = new Set<number>(tris as unknown as number[]);
  const keep: number[] = [];
  outer: for (const t of tris) {
    for (let k = 0; k < 3; k++) {
      const o = 9 * t + 3 * k;
      const near = map.get(`${positions[o]}|${positions[o + 1]}|${positions[o + 2]}`);
      if (near) for (const n of near) if (!sel.has(n)) continue outer;
    }
    keep.push(t);
  }
  return Uint32Array.from(keep).sort();
}

/** Area-weighted average outward normal of a triangle selection (matches the
 *  Rust `average_normal`: sum of area vectors, normalized). `positions` is the
 *  triangle soup (9 floats/tri). Returns null for an empty/degenerate set. */
function selectionNormal(
  positions: Float32Array | undefined,
  tris: Uint32Array
): [number, number, number] | null {
  if (!positions || tris.length === 0) return null;
  let nx = 0;
  let ny = 0;
  let nz = 0;
  for (const t of tris) {
    const o = 9 * t;
    const e1x = positions[o + 3] - positions[o];
    const e1y = positions[o + 4] - positions[o + 1];
    const e1z = positions[o + 5] - positions[o + 2];
    const e2x = positions[o + 6] - positions[o];
    const e2y = positions[o + 7] - positions[o + 1];
    const e2z = positions[o + 8] - positions[o + 2];
    nx += 0.5 * (e1y * e2z - e1z * e2y);
    ny += 0.5 * (e1z * e2x - e1x * e2z);
    nz += 0.5 * (e1x * e2y - e1y * e2x);
  }
  const len = Math.hypot(nx, ny, nz);
  if (len < 1e-12) return null;
  return [nx / len, ny / len, nz / len];
}

/** Area-weighted centroid of a triangle selection (mm) — the point a remote
 *  mass's couple transports about, and where a mass CG initializes (DESIGN §16
 *  dec. 7). `positions` is the triangle soup (9 floats/tri). Null when empty. */
export function selectionCentroid(
  positions: Float32Array | undefined,
  tris: Uint32Array
): [number, number, number] | null {
  if (!positions || tris.length === 0) return null;
  let cx = 0;
  let cy = 0;
  let cz = 0;
  let wsum = 0;
  for (const t of tris) {
    const o = 9 * t;
    // Triangle centroid + (twice) area weight.
    const e1x = positions[o + 3] - positions[o];
    const e1y = positions[o + 4] - positions[o + 1];
    const e1z = positions[o + 5] - positions[o + 2];
    const e2x = positions[o + 6] - positions[o];
    const e2y = positions[o + 7] - positions[o + 1];
    const e2z = positions[o + 8] - positions[o + 2];
    const ax = e1y * e2z - e1z * e2y;
    const ay = e1z * e2x - e1x * e2z;
    const az = e1x * e2y - e1y * e2x;
    const w = Math.hypot(ax, ay, az); // 2·area
    const gx = (positions[o] + positions[o + 3] + positions[o + 6]) / 3;
    const gy = (positions[o + 1] + positions[o + 4] + positions[o + 7]) / 3;
    const gz = (positions[o + 2] + positions[o + 5] + positions[o + 8]) / 3;
    cx += w * gx;
    cy += w * gy;
    cz += w * gz;
    wsum += w;
  }
  if (wsum < 1e-12) return null;
  return [cx / wsum, cy / wsum, cz / wsum];
}

/** Resolved load vector of a force BC for the solver: the direction × the
 *  magnitude in "direction" mode, the components verbatim otherwise. */
function resolveForce(bc: Bc): [number, number, number] {
  if (bc.forceMode === "direction" && bc.forceDir) {
    const m = bc.forceMag ?? 0;
    return [bc.forceDir[0] * m, bc.forceDir[1] * m, bc.forceDir[2] * m];
  }
  return bc.force ?? [0, 0, 0];
}

/** Resolved acceleration vector (mm/s²) of an accel BC: direction × magnitude
 *  in "direction" mode, components verbatim otherwise (mirrors resolveForce). */
function resolveAccel(bc: Bc): [number, number, number] {
  if (bc.accelMode === "direction" && bc.accelDir) {
    const m = bc.accelMag ?? 0;
    return [bc.accelDir[0] * m, bc.accelDir[1] * m, bc.accelDir[2] * m];
  }
  return bc.accel ?? [0, 0, 0];
}

/** Magnitude a force should carry when switching into direction mode: the
 *  explicit forceMag, else the length of the current component vector, else a
 *  sensible 10 N default. */
function forceMagFor(bc: Bc): number {
  if (bc.forceMag != null) return bc.forceMag;
  const f = bc.force;
  const len = f ? Math.hypot(f[0], f[1], f[2]) : 0;
  return len || 10;
}

/** Bounding-box volume of the loaded model (mm³), 0 without a model. */
function bboxVolume(s: AppState): number {
  const b = s.model?.bbox;
  if (!b) return 0;
  return Math.max(0, (b[3] - b[0]) * (b[4] - b[1]) * (b[5] - b[2]));
}

/** Target cell count of the active resolution. Custom mode derives it from
 *  the user's cell SIZE and the part's bbox (engine-capped 10k–4M). */
function resolutionCells(s: AppState): number {
  if (s.resolution === "custom") {
    const vol = bboxVolume(s);
    if (vol <= 0 || s.customH <= 0) return RESOLUTIONS.normal;
    return Math.min(4_000_000, Math.max(10_000, Math.round(vol / s.customH ** 3)));
  }
  return RESOLUTIONS[s.resolution];
}

/** Push the analysis resolution to the engine: a preset targets a SOLID-cell
 *  count (the engine sizes the cell from the part volume); custom pins the exact
 *  cell size. */
async function pushResolution(get: () => AppState) {
  const s = get();
  if (s.resolution === "custom" && s.customH > 0) {
    await engine.setVoxelSize(s.customH);
  } else {
    await engine.setResolution(resolutionCells(get()));
  }
}

/** Push the voxel-snap wall to the engine from the current print settings. */
async function pushSnap(get: () => AppState) {
  const s = get();
  if (!s.model) return; // nothing loaded yet — loadFile pushes the snap
  await engine.setSnapWall(
    s.snapVoxel && !isIsotropic(s.material) ? s.perimeters * s.lineWidth : 0
  );
}

/** (Re)build the Mesh-view voxel hull: full, or voxel-true cut by the
 *  section plane (whole cells dropped — the interior cells become visible,
 *  so the skin thickness can be inspected instead of a planar cut). */
async function refreshMeshView(set: SetState, get: () => AppState): Promise<boolean> {
  const st = get();
  if (!st.model || st.viewMode !== "mesh") return true;
  // Inherent-strain layer view: voxel hull up to the scrubbed build layer,
  // cells colored by their per-element strain source (∝ density). Uses the
  // material shrink (XY/Z) to scale the reported source magnitude.
  if (st.strainView) {
    try {
      const shrinkXy = Math.abs(st.material.shrink);
      const shrinkZ = Math.abs(st.material.shrinkZ ?? st.material.shrink);
      const layer = st.strainLayer > 0 ? st.strainLayer : 1_000_000;
      const { hull, values, edges, max, nz } = await engine.inherentStrainVoxels(
        layer,
        shrinkXy,
        shrinkZ
      );
      if (get().viewMode !== "mesh" || !get().strainView) return true;
      set({
        strainLayerMax: nz,
        strainLayer: get().strainLayer > 0 ? Math.min(get().strainLayer, nz) : nz,
        strainPeakMPa: max,
      });
      sceneEvents.onVoxelCutActive?.(false);
      sceneEvents.onMeshFieldColor?.(true);
      sceneEvents.onVoxelMesh?.(hull, edges, values);
      return true;
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
      return false;
    }
  }
  sceneEvents.onMeshFieldColor?.(false);
  const wall = st.perimeters * st.lineWidth;
  const cutting = st.sectionOn && lastSectionPlane !== null;
  try {
    const { hull, edges, density, info } = await engine.voxelMeshCut(
      cutting ? lastSectionPlane : null,
      wall,
      st.topBottomLayers * st.layerHeight,
      st.printInfill
    );
    if (get().viewMode !== "mesh") return true; // user moved on mid-fetch
    set({ voxelInfo: info, voxelMeshReady: true });
    sceneEvents.onVoxelCutActive?.(cutting);
    sceneEvents.onVoxelMesh?.(hull, edges, density);
    return true;
  } catch (e) {
    set({ error: e instanceof Error ? e.message : String(e) });
    return false;
  }
}

/** Eagerly build + cache the analysis voxel hull on the scene so the Mesh view
 *  is available INSTANTLY — including DURING a solve/optimization, when the
 *  single worker is blocked inside the WASM solver and can't serve a fresh
 *  request. Builds the full (uncut) hull; section re-cuts happen lazily once
 *  the worker is free again. Skips when a current hull is already cached. */
async function prebuildMeshView(set: SetState, get: () => AppState) {
  const st = get();
  if (!st.model || st.voxelMeshReady) return;
  const wall = st.perimeters * st.lineWidth;
  try {
    const { hull, edges, density, info } = await engine.voxelMeshCut(
      null,
      wall,
      st.topBottomLayers * st.layerHeight,
      st.printInfill
    );
    set({ voxelInfo: info, voxelMeshReady: true });
    sceneEvents.onVoxelCutActive?.(false);
    // The scene retains the hull and only shows it when the Mesh view is active
    // (refreshView gates voxelGroup visibility) — caching it now is invisible
    // until the user switches to Mesh, mid-run or after.
    sceneEvents.onVoxelMesh?.(hull, edges, density);
  } catch {
    // Non-fatal: the Mesh view just stays lazy (built on first entry).
  }
}

/** DESTRUCTIVE reset — geometry/grid changes only. The stashed results sit on
 *  the OLD node grid (or moved part), so they can't be shown correctly: drop
 *  the whole set (engine stash included) and snap out of any result view. */
function invalidateResults(set: (p: Partial<AppState>) => void, get: () => AppState) {
  clearEnvelopeCache();
  sceneEvents.onGapCells?.(null, 0);
  set({
    gapAlert: null,
    gapShown: null,
    check: null,
    stats: null,
    hasResult: false,
    optSummary: null,
    optMinSf: null,
    printedStats: null,
    results: [],
    activeResultId: null,
    resultEpochs: { ...ZERO_EPOCHS },
    regionInfos: [],
    regionVisible: [],
    densityThreshold: 0,
    resultField: "u",
    fieldRange: null,
    legendMin: null,
    legendMax: null,
  });
  session.invalidateSolution();
  void engine.clearResults();
  sceneEvents.onLegendRange?.(null, null);
  sceneEvents.onScalarField?.(null);
  sceneEvents.onRegions?.(null);
  sceneEvents.onResultSolid?.(false);
  sceneEvents.onVertexDensity?.(null);
  sceneEvents.onDisplacements?.(null, null);
  sceneEvents.onOptShape?.(null, null);
  if (get().viewMode !== "setup" && get().viewMode !== "mesh") {
    set({ viewMode: "setup" });
    sceneEvents.onViewState?.("setup", get().deformScale);
  }
}

/** Clear the LIVE result + deformed view (stats, hasResult, the deformed scene)
 *  WITHOUT dropping the stashed roster — used when switching workspaces so one
 *  workspace's output can't masquerade as the other's (Build Sim warp leaking
 *  into Analyze, etc.). Roster results stay re-selectable. */
function clearLiveResultView(set: (p: Partial<AppState>) => void, get: () => AppState) {
  set({
    check: null,
    stats: null,
    hasResult: false,
    optSummary: null,
    optMinSf: null,
    printedStats: null,
    activeResultId: null,
    resultField: "u",
    fieldRange: null,
    legendMin: null,
    legendMax: null,
    buildResult: null,
    // The exaggeration belonged to the result being cleared (Build Sim derives
    // a result-specific deformScale) — don't leak it into the next workspace.
    deformScale: 1,
  });
  session.invalidateSolution();
  sceneEvents.onLegendRange?.(null, null);
  sceneEvents.onScalarField?.(null);
  sceneEvents.onPeelMap?.(null, null, 0);
  sceneEvents.onRegions?.(null);
  sceneEvents.onResultSolid?.(false);
  sceneEvents.onVertexDensity?.(null);
  sceneEvents.onDisplacements?.(null, null);
  sceneEvents.onOptShape?.(null, null);
  if (get().viewMode !== "setup" && get().viewMode !== "mesh") {
    set({ viewMode: "setup" });
    sceneEvents.onViewState?.("setup", get().deformScale);
  }
}

/** NON-destructive — bump the given input epochs so the dependent retained
 *  results badge "re-run needed" while staying viewable on the same grid.
 *  No-op when nothing is retained. */
function markResultsStale(
  set: (p: Partial<AppState>) => void,
  get: () => AppState,
  ...keys: (keyof ResultEpochs)[]
) {
  if (get().results.length === 0) return;
  const ep = { ...get().resultEpochs };
  for (const k of keys) ep[k] += 1;
  set({ resultEpochs: ep });
  // The orientation map was swept from the now-stale inputs — delete it
  // outright (unlike results it has no staleness badge of its own). Same for
  // the §20 settings landscape.
  clearOrientationSweep();
  clearSettingsSweep();
}

/** Insert a freshly-computed (single-step) result, REPLACING every prior result
 *  of the same kind — including the per-step entries of an earlier multi-step
 *  solve, which a single-step re-run supersedes — and keep the set ordered. */
function upsertResult(set: (p: Partial<AppState>) => void, get: () => AppState, entry: ResultEntry) {
  const next = get().results.filter((r) => r.kind !== entry.kind);
  next.push(entry);
  set({ results: sortResults(next, get().loadSteps) });
}

/** Skin-resolution provenance cell — how many cell layers model the wall. */
function skinResLabel(p: { skinLayers: number; compositeSkin: boolean }): string {
  return p.compositeSkin
    ? `${p.skinLayers.toFixed(2)} layers · composite`
    : `${p.skinLayers} cell layer${p.skinLayers === 1 ? "" : "s"}`;
}

/** Density-level provenance cell, e.g. "10 · 50 · 100 %". */
function levelsLabel(sm: OptSummary): string {
  return `${sm.bins.map((b) => `${Math.round(b.density * 100)}`).join(" · ")} %`;
}

/** Optimizer-run provenance cell: iterations, passes, wall time. */
function optRunLabel(sm: OptSummary): string {
  return `${sm.iterations} it${sm.passes > 1 ? ` · ${sm.passes} passes` : ""} · ${sm.seconds.toFixed(1)} s`;
}

/** Analysis-grid summary line for the provenance card. */
function meshLabel(s: AppState): ProvVal {
  const vi = s.voxelInfo;
  return vi
    ? {
        v: vi.h,
        kind: "length",
        prefix: "h ",
        // Just the solid voxel count — the bounding-box total is redundant with
        // the grid dims and only counts empty space the analysis skips.
        suffix: ` · ${Math.round(vi.solid / 1000)}k voxels`,
      }
    : "—";
}

/** Shared deformation reference = the LOWEST-deflection retained result (min
 *  max |u|). Feeding this same value to the viewer for EVERY result keeps the
 *  exaggeration factor equal across switches, so a stiffer result visibly
 *  deflects less than a softer one instead of each self-normalizing. `extra`
 *  folds in a result that's being created before it's in the set. */
function referenceMaxDisp(results: ResultEntry[], extra?: number): number {
  let m = Infinity;
  for (const r of results) if (r.maxDisplacement > 0) m = Math.min(m, r.maxDisplacement);
  if (extra && extra > 0) m = Math.min(m, extra);
  return Number.isFinite(m) && m > 0 ? m : 1;
}

/** The color range to PIN for the field currently on screen, used to hold the
 *  legend fixed while stepping through load cases (and as the "fit" target).
 *  |u| anchors at 0; signed components and stress/SF fields take the scene-
 *  reported data range. Null when there's nothing concrete to pin yet. */
function currentLegendRange(s: AppState): [number, number] | null {
  const fr = s.fieldRange;
  if (s.resultField === "u") {
    const max =
      fr?.max ?? s.results.find((r) => r.id === s.activeResultId)?.maxDisplacement ?? 0;
    return max > 0 ? [0, max] : null;
  }
  return fr ? [fr.min, fr.max] : null;
}

// ---- envelope (worst case across load steps) ----

/** The FieldServer holds the reduced-envelope fields (keyed `${kind}::${field}`).
 *  Cleared whenever the result set is rebuilt (new solve / grid drop) — the
 *  stashes it reduces over would no longer match. */
function clearEnvelopeCache() {
  fieldServer.clearEnvelopeCache();
  // The orientation sweep (DESIGN §15) reduces over the same stashes — every
  // invalidation that stales the envelope stales it too. The §20 settings
  // landscape was swept on the (now dropped) analysis grid: same treatment.
  clearOrientationSweep();
  clearSettingsSweep();
}

/** Drop the orientation sweep + preview (DESIGN §15): restores the true pose
 *  and orphans a sweep still in flight via the token (its resolve is
 *  discarded). Called on envelope invalidation AND whenever loads/inputs
 *  change (`markResultsStale`) — the map was computed from the old inputs. */
function clearOrientationSweep() {
  orientToken++;
  const s = useStore.getState();
  if (s.orientSel) sceneEvents.onOrientationPreview?.(null);
  if (s.orientSweep || s.orientSel || s.orientProgress) {
    useStore.setState({ orientSweep: null, orientSel: null, orientProgress: null });
  }
}

/** Monotone token orphaning in-flight orientation sweeps on invalidation. */
let orientToken = 0;

/** Monotone token orphaning in-flight SETTINGS sweeps (DESIGN §20). */
let settingsToken = 0;

/** Drop the settings landscape (DESIGN §20): it was swept from inputs that
 *  just changed, and unlike a result it carries no staleness badge. Apply
 *  restores it deliberately — writing the winner's own settings must not
 *  delete the map that produced them. */
function clearSettingsSweep() {
  settingsToken++;
  const s = useStore.getState();
  if (s.settingsSweep || s.settingsProgress || s.settingsApplied || s.settingsLive) {
    useStore.setState({
      settingsSweep: null,
      settingsProgress: null,
      settingsApplied: null,
      settingsLive: null,
    });
  }
}

/** Register the INCLUDED load steps as engine cases for a settings sweep —
 *  the same registration `runOptimize` does (DESIGN §13/§16), so the sweep's
 *  SF envelope covers exactly the steps the optimizer would. */
async function pushSweepLoadCases(get: () => AppState) {
  const st = get();
  await engine.clearLoadCases();
  const included = st.loadSteps.filter((s) => s.includeInOptimize);
  if (st.loadSteps.length > 1 && included.length >= 2) {
    for (const step of included) {
      await engine.setBcs(effectiveBcs(st.bcs, step));
      await engine.addLoadCase(step.weight);
    }
  } else if (st.loadSteps.length > 1 && included.length === 1) {
    await engine.setBcs(effectiveBcs(st.bcs, included[0]));
  } else {
    await pushBcs(get);
  }
}

/** Merge a full-map backfill into the landscape it extended: the candidate
 *  lists concatenate, and the winner is re-decided over ALL of them (the
 *  backfill can surface a lighter feasible cell the search never probed). */
function mergeSweep(
  prev: SettingsSweepResult | null,
  next: SettingsSweepResult
): SettingsSweepResult {
  if (!prev) return next;
  const candidates = [...prev.candidates, ...next.candidates];
  const feasibleOnes = candidates.filter((c) => c.feasible);
  // Same rule as the kernel's search (§20 dec. 8): lighter wins, and inside a
  // 1 % weight tie the higher measured safety factor does.
  const winner =
    feasibleOnes.length > 0
      ? feasibleOnes.reduce((a, b) => {
          if (b.massGrams < a.massGrams * 0.99) return b;
          if (b.massGrams <= a.massGrams * 1.01) return b.sf > a.sf ? b : a;
          return a;
        })
      : (candidates.reduce((a, b) => (b.sf > a.sf ? b : a), candidates[0]) ?? null);
  return {
    ...next,
    candidates,
    winner: winner ?? null,
    feasible: feasibleOnes.length > 0,
    bestSf: Math.max(prev.bestSf, next.bestSf),
    // The riser ratio belongs to the WINNER, and the backfill may have moved
    // it; only `next` re-measured one, so keep it when the winner came from
    // there. (`rawMin` rides along for the same reason — it equals `sf` now.)
    ...(winner &&
    next.winner &&
    winner.wallIndex === next.winner.wallIndex &&
    winner.densityIndex === next.winner.densityIndex
      ? { rawMin: next.rawMin, riserRatio: next.riserRatio }
      : { rawMin: prev.rawMin, riserRatio: prev.riserRatio }),
    solves: prev.solves + next.solves,
    // A backfilled map has nothing left pruned — every cell is solved. Nor was
    // it stopped at the ceiling: the merge only happens over a full map.
    prunedWalls: [],
    ceilingStop: false,
  };
}

/** One in-flight preview-field fetch at a time; while the user drags across
 *  the heatmap only the LATEST selection is fetched when the current request
 *  resolves (trailing-edge coalescing — the worker never floods). */
let orientFetchBusy = false;

function orientFetchField(set: SetState, get: () => AppState) {
  if (orientFetchBusy) return;
  orientFetchBusy = true;
  void (async () => {
    try {
      for (;;) {
        const sel = get().orientSel;
        const sw = get().orientSweep;
        if (!sel || !sw) break;
        const dir = orientDir(-90 + sel.ip * sw.stepDeg, -90 + sel.ir * sw.stepDeg);
        // The §15 orientation preview samples the LAYER criterion, which is a
        // cell quantity with no surface-shell analogue — the surface reading
        // borrows the STL geometry, so it borrows the STL sampling here too.
        const surf = get().resultSurface;
        const values = await engine.layerSfField(dir, sw.ids, surf === "voxel" ? "voxel" : "stl");
        const now = get().orientSel;
        if (!now) break;
        if (now.ip !== sel.ip || now.ir !== sel.ir) continue; // stale — refetch newest
        let lo = Infinity;
        let hi = -Infinity;
        for (const v of values) {
          if (!Number.isFinite(v)) continue; // NaN = grey-masked ring cells
          if (v < lo) lo = v;
          if (v > hi) hi = v;
        }
        if (!Number.isFinite(lo) || lo === hi) {
          lo = 0;
          hi = Math.max(hi, 1);
        }
        sceneEvents.onScalarField?.(values, true, false, { min: lo, max: hi });
        set({ fieldRange: { min: lo, max: hi } });
        const after = get().orientSel;
        if (!after || (after.ip === sel.ip && after.ir === sel.ir)) break;
        // selection moved during the push — go around once more
      }
    } catch {
      get().clearOrientationPreview(); // result vanished mid-fetch
    } finally {
      orientFetchBusy = false;
    }
  })();
}

/** Stage the viewport for the §20 live preview: the Results view, undeformed
 *  (a candidate is not a result — it has no retained displacement), with the
 *  scalar field driven straight from the sweep's pushes. Same staging as the
 *  §15 orientation preview.
 *
 *  The field KIND is switched to the criterion SF up front (§15 does the same
 *  with `sfz`): the pushes carry safety factors, and leaving the previous
 *  field's name on the legend labelled them "Displacement |u|, mm" — a legend
 *  that names the wrong quantity is worse than no legend. Set directly, not
 *  through `setResultField`: that re-fetches from the live solution, which the
 *  sweep is busy replacing. */
async function enterSettingsPreview(set: SetState, get: () => AppState) {
  if (get().viewMode !== "deformed") await get().setViewMode("deformed");
  sceneEvents.onSectionVolume?.(null);
  const st = get();
  snapshotCriterionView(set, st);
  const kind = criterionKind(st.sfMeasure);
  set({ resultField: kind });
  sceneEvents.onShowExtremes?.(st.showExtremes, fieldUnit(kind));
  // Banded at the target, exactly like the delivered result — every candidate
  // reads "holds / does not hold" at a glance, and the winner's view is the
  // same picture the search was drawing all along.
  get().setBandCount(2);
  const model = st.model;
  if (model && st.resultSurface === "stl") {
    sceneEvents.onScalarField?.(null);
    sceneEvents.onDisplacements?.(new Float32Array(model.triCount * 9), {
      maxDisplacement: referenceMaxDisp(get().results),
    });
  }
}

/** Paint one candidate's safety-factor field. The color scale is PINNED to
 *  [0, 2 × target] with the boundary at the target, so the candidates are
 *  comparable to each other frame to frame — an auto-fit scale would make
 *  every candidate look equally (un)safe. */
function pushSettingsPreviewField(set: SetState, get: () => AppState, values: Float32Array) {
  const hi = 2 * Math.max(get().settingsSfTarget, 0.5);
  sceneEvents.onScalarField?.(values, true, false, { min: 0, max: hi });
  set({ fieldRange: { min: 0, max: hi }, legendMin: 0, legendMax: hi });
  sceneEvents.onLegendRange?.(0, hi);
}

/** Retain the winner as a selectable result (§20). The engine left the
 *  winner's own solve live, so this only stashes it and builds the roster
 *  entry — no extra work. */
async function retainSettingsResult(
  set: SetState,
  get: () => AppState,
  sweep: SettingsSweepResult,
  w: SettingsCandidate
) {
  const st = get();
  const id: string = "settings";
  try {
    await engine.stashResult(id);
  } catch {
    return; // no live solution (nothing was solved) — nothing to retain
  }
  const step = activeStep(get());
  const entry: ResultEntry = {
    id,
    kind: "settings",
    loadStepId: step?.id ?? st.loadSteps[0]?.id ?? "",
    loadStepName: step?.name ?? st.loadSteps[0]?.name ?? "",
    label: `Settings · ${w.wall} × ${Math.round(w.density * 100)} %`,
    maxDisplacement: w.maxDisplacement,
    massGrams: w.massGrams,
    minSf: w.sf,
    converged: w.converged,
    provTitle: sweep.feasible ? "Settings optimizer — lightest feasible" : "Settings optimizer — best achievable",
    provRows: [
      ["Walls", `${w.wall} × ${st.lineWidth} mm`],
      ["Top/bottom", `${w.topBottomLayers} × ${st.layerHeight} mm`],
      ["Infill", `${Math.round(w.density * 100)} % ${st.pattern}`],
      ["Target SF", `${sweep.target} (${sweep.sfMeasure})`],
      ["Search", `${sweep.solves} solves · ${sweep.candidates.length} settings`],
    ],
    epochs: { ...get().resultEpochs },
  };
  upsertResult(set, get, entry);
  set({ hasResult: true });
  // Route through the normal result switch so the viewport gets the stash's
  // displacements + legend exactly like any other result.
  await get().selectResult(id);
  // Land on the criterion's own view with the binding point pinned — the
  // number in the panel and the red spot in the viewport are the same fact.
  await showCriterionField(set, get, sweep.worst);
}

/** The criterion field kind for an SF measure — what §17 and §20 actually
 *  score, and therefore what they must plot. */
function criterionKind(measure: string): string {
  return measure === "material" ? "sfmx" : measure === "layer" ? "sfzx" : "sfx";
}

/** Remember the plot the criterion view is about to replace (once per visit —
 *  the live preview snapshots first, the delivered result must not overwrite
 *  it with the preview's own state). */
function snapshotCriterionView(set: SetState, cur: AppState) {
  if (cur.criterionViewPrev) return;
  set({
    criterionViewPrev: {
      resultField: cur.resultField,
      bandedContour: cur.bandedContour,
      bandCount: cur.bandCount,
      legendMin: cur.legendMin,
      legendMax: cur.legendMax,
      showExtremes: cur.showExtremes,
    },
  });
}

/** Show the CRITERION safety-factor field — the very field the reported number
 *  is reduced from (masked smoothing, support singularity greyed) — banded at
 *  the target with the min/max markers on, so the number in the panel and the
 *  red spot in the viewport are the same fact. The previous plot state is
 *  snapshotted and restored as soon as another result is selected. */
async function showCriterionField(
  set: SetState,
  get: () => AppState,
  worst: CriterionWorst | null
) {
  const cur = get();
  snapshotCriterionView(set, cur);
  await get().setResultField(criterionKind(cur.sfMeasure));
  const target = get().settingsSfTarget;
  get().setLegendRange(0, 2 * target);
  get().setBandCount(2);
  if (!get().showExtremes) get().setShowExtremes(true);
  if (worst) {
    appendLog(
      set,
      `  binding point: SF ${worst.sf.toFixed(2)} at ` +
        `(${worst.x.toFixed(1)}, ${worst.y.toFixed(1)}, ${worst.z.toFixed(1)}) mm — ` +
        "marked in the viewport"
    );
  }
}

/** Undo `showCriterionField` — called when the user moves to a result the
 *  criterion view was not computed for. */
function restoreCriterionView(set: SetState, get: () => AppState) {
  const prev = get().criterionViewPrev;
  if (!prev) return;
  set({ criterionViewPrev: null });
  get().setBandCount(prev.bandCount);
  if (!prev.bandedContour && get().bandedContour) get().toggleBandedContour();
  get().setLegendRange(prev.legendMin, prev.legendMax);
  if (get().showExtremes !== prev.showExtremes) get().setShowExtremes(prev.showExtremes);
  void get().setResultField(prev.resultField);
}

/** Layer normal n = Rx(pitch)·Ry(roll)·ẑ — must match core orient.rs. */
function orientDir(pitchDeg: number, rollDeg: number): [number, number, number] {
  const p = (pitchDeg * Math.PI) / 180;
  const r = (rollDeg * Math.PI) / 180;
  return [Math.sin(r), -Math.sin(p) * Math.cos(r), Math.cos(p) * Math.cos(r)];
}

/** Display an envelope result: undeformed geometry (it has no single
 *  displacement state) colored by the worst-case scalar field. */
async function showEnvelope(set: SetState, get: () => AppState, e: ResultEntry) {
  const model = get().model;
  if (!model) return;
  // The reduction runs on the smooth-surface fields — force the STL surface.
  if (get().resultSurface === "voxel") {
    set({ resultSurface: "stl" });
    sceneEvents.onResultSurface?.("stl");
  }
  session.invalidateSolution();
  sceneEvents.onResultSolid?.(false);
  // Zero displacement buffer → the part sits undeformed; the worst-case contour
  // carries the meaning. Length matches the surface soup (9 floats per triangle).
  const zero = new Float32Array(model.triCount * 9);
  sceneEvents.onScalarField?.(null);
  sceneEvents.onDisplacements?.(zero, { maxDisplacement: referenceMaxDisp(get().results) });
  await pushScalarField(set, get); // envelope branch reduces + paints the field
}

/** Standard analysis across MULTIPLE load steps (DESIGN §13). Solves every step
 *  — steps that share fixtures reuse the cached multigrid hierarchy, so only the
 *  forces (cheap RHS) change between them — stashes each as a per-step result
 *  (`kind::stepId`), then displays the active step. Single-step projects never
 *  reach here: `runSolve` keeps its byte-identical path. THROWS on cancel /
 *  solver error (runSolve's catch handles it); returns early (no throw) when a
 *  step is under-constrained. */
async function solveAllSteps(set: SetState, get: () => AppState) {
  const st0 = get();
  const steps = st0.loadSteps;
  const m = st0.material;
  const printed = st0.analyzeMode === "printed";
  const curve = st0.curves[st0.pattern];
  const kind: ResultKind = printed ? "asprinted" : "solid";
  const activeId = st0.activeLoadStepId;

  appendLog(set, `Solve ${steps.length} load steps — ${printed ? "as printed" : "solid"}, ${m.name}`);
  await logGridInfo(set);
  clearEnvelopeCache(); // the previous solve's reduced fields no longer apply

  // 1) Validate every step up front (each may toggle different supports), so a
  //    bad step aborts cleanly instead of leaving a half-built roster.
  for (let i = 0; i < steps.length; i++) {
    set({ busy: `Checking load step ${i + 1}/${steps.length}: ${steps[i].name}…` });
    await engine.setBcs(effectiveBcs(st0.bcs, steps[i]));
    const report = await engine.check();
    if (steps[i].id === activeId) set({ check: report });
    if (!report.ok) {
      const bad = report.components.find((c) => !c.constrained && c.mode);
      set({ activeLoadStepId: steps[i].id, check: report });
      pushBcGlyphs(get);
      sceneEvents.onAnimateMode?.(bad?.mode ?? null);
      appendLog(set, `Solve aborted: load step "${steps[i].name}" is under-constrained`);
      set({
        busy: null,
        error:
          report.islandCount > 1
            ? `Load step "${steps[i].name}" has ${report.islandCount} disconnected parts and is under-constrained — see the animated motion.`
            : `Load step "${steps[i].name}" is under-constrained — the animation shows the free motion. Add or extend supports.`,
      });
      return;
    }
  }

  // 2) Cache the voxel hull once (BC-independent) so the Mesh view is viewable
  //    during the blocking solves.
  await prebuildMeshView(set, get);

  // 3) Solve each step, stash it, build its result entry.
  const entries: ResultEntry[] = [];
  let displayStats: SolveStats | null = null;
  let displayPrinted: PrintedSummary | null = null;
  let displayMinSf: Awaited<ReturnType<typeof computeMinSf>> = null;
  for (let i = 0; i < steps.length; i++) {
    const step = steps[i];
    // The residual poll doubles as a liveness ticker in the busy chip.
    const stepBusy = `Solving load step ${i + 1}/${steps.length}: ${step.name}`;
    set({ busy: `${stepBusy}…`, solveResiduals: [] });
    await engine.setBcs(effectiveBcs(st0.bcs, step));
    const stop = session.startResidualPoll((r) =>
      set({ solveResiduals: r, busy: `${stepBusy} — iteration ${r.length}…` })
    );
    let stats: SolveStats;
    let printedSummary: PrintedSummary | null = null;
    try {
      if (printed) {
        const out = await engine.solvePrinted({
          infillPct: st0.printInfill,
          exponent: curve.exponent,
          coeff: curve.coeff,
          perimeters: st0.perimeters,
          lineWidth: st0.lineWidth,
          topBottomLayers: st0.topBottomLayers,
          layerHeight: st0.layerHeight,
          anisotropic: st0.anisotropicInfill,
          tiRatios: activeTiRatios(st0),
        });
        stats = out.stats;
        printedSummary = {
          massGrams: out.stats.massGrams,
          massSolidGrams: out.stats.massSolidGrams,
          skinLayers: out.stats.skinLayers,
          compositeSkin: out.stats.compositeSkin,
          infillPct: st0.printInfill,
          pattern: st0.pattern,
          perimeters: st0.perimeters,
          lineWidth: st0.lineWidth,
          minSf: null,
          sfGoverns: null,
        };
      } else {
        const out = await engine.solve();
        stats = out.stats;
      }
    } finally {
      stop();
    }
    // Per-step min safety factor (printed only). Don't cache the fields — a
    // non-displayed step's sf would otherwise shadow the displayed one.
    let minSf: number | null = null;
    if (printed) {
      set({ busy: `Computing safety factors: ${step.name}…` });
      const sf = await computeMinSf(false);
      if (sf) minSf = sf.minSf;
      if (step.id === activeId) displayMinSf = sf;
    }
    const rid = resultStashId(kind, step.id, false);
    await engine.stashResult(rid);
    const cur = get();
    const rows: [string, ProvVal][] = printedSummary
      ? [
          ["Load step", step.name],
          ["Infill", `${printedSummary.infillPct}% ${printedSummary.pattern}`],
          ["Skin", { v: printedSummary.lineWidth, kind: "length", prefix: `${printedSummary.perimeters} × ` }],
          ["Skin resolution", skinResLabel(printedSummary)],
          ["Material", m.name],
          ["Mesh", meshLabel(cur)],
          [stats.converged ? "Solved" : "Stopped at cap", `${stats.iterations} it · ${stats.seconds.toFixed(1)} s`],
          ["Advisory", "homogenized · linear static"],
        ]
      : [
          ["Load step", step.name],
          ["Model", "fully dense E₀"],
          ["Material", m.name],
          ["Mesh", meshLabel(cur)],
          [stats.converged ? "Solved" : "Stopped at cap", `${stats.iterations} it · ${stats.seconds.toFixed(1)} s`],
        ];
    entries.push({
      id: rid,
      kind,
      loadStepId: step.id,
      loadStepName: step.name,
      label: printed ? `As printed · ${st0.printInfill}% ${st0.pattern}` : "Solid material",
      maxDisplacement: stats.maxDisplacement,
      massGrams: printedSummary ? printedSummary.massGrams : null,
      minSf,
      converged: stats.converged,
      provTitle: `${printed ? "As printed" : "Solid material"} · ${step.name}`,
      provRows: rows,
      epochs: { ...cur.resultEpochs },
    });
    appendLog(
      set,
      `  ${step.name}: max |u| ${stats.maxDisplacement.toExponential(2)} mm` +
        (printed && minSf != null ? `, min SF ${minSf.toFixed(2)}×` : "") +
        (stats.converged ? "" : " — UNCONVERGED")
    );
    if (step.id === activeId) {
      displayStats = stats;
      displayPrinted = printedSummary;
    }
  }

  // 4) Display the active step: make its stash the live solution and paint it.
  //    (Every step was solved; the active one is what the user was editing.)
  const finalStats = displayStats!; // the active step is always one of `steps`
  const activeRid = resultStashId(kind, activeId, false);
  const roster = withEnvelope(
    sortResults([...st0.results.filter((r) => r.kind !== kind), ...entries], steps),
    steps
  );
  session.invalidateSolution();
  set({ busy: "Preparing result views…" });
  const disp = await engine.activateResult(activeRid);
  sceneEvents.onLegendRange?.(null, null);
  const anyUnconverged = entries.some((e) => !e.converged);
  set({
    results: roster,
    activeResultId: activeRid,
    stats: finalStats,
    printedStats: displayPrinted
      ? {
          ...displayPrinted,
          minSf: displayMinSf?.minSf ?? null,
          sfGoverns: displayMinSf?.governs ?? null,
          sfRiser: displayMinSf?.riserRatio ?? null,
        }
      : null,
    solveResiduals: finalStats.residuals ?? [],
    solveTol: finalStats.tol ?? get().solveTol,
    hasResult: true,
    viewMode: "deformed",
    busy: null,
    resultField: "u",
    fieldRange: null,
    legendMin: null,
    legendMax: null,
    notice: anyUnconverged
      ? "Some load steps did not converge (stopped at the iteration cap) — those results are only indicative. A coarser resolution converges reliably."
      : displayPrinted && !displayPrinted.compositeSkin && displayPrinted.skinLayers === 1
        ? "The wall is only one voxel layer thick at this resolution — printed-mode results are coarse. Raise the resolution in Properties, or enable composite skin."
        : null,
  });
  sceneEvents.onResultSolid?.(false); // a standard solve is never the optimized solid body
  sceneEvents.onScalarField?.(null);
  sceneEvents.onDisplacements?.(disp, { maxDisplacement: referenceMaxDisp(roster) });
  sceneEvents.onViewState?.("deformed", get().deformScale);
  if (get().resultSurface === "voxel") {
    try {
      await session.loadVoxelResult();
    } catch {
      set({ resultSurface: "stl" });
      sceneEvents.onResultSurface?.("stl");
    }
  }
  appendLog(
    set,
    `Solve complete: ${steps.length} load steps. Showing "${activeStep(get())?.name ?? ""}".`
  );
}

/** After a multi-step optimization, evaluate the SINGLE optimized design under
 *  every load step so the Results roster offers each one — not just the
 *  optimizer's primary case (DESIGN §13). The optimized stress eps is
 *  BC-independent, so each step is a fresh loads/supports solve (shared-support
 *  steps reuse the cached multigrid hierarchy) via engine.solveOptimized().
 *  Returns the per-step optimized entries (`optimized::stepId`); the caller
 *  folds in the baselines + envelope and chooses which to display. A step that's
 *  under-constrained on its own is skipped, never fatal — the optimize result is
 *  already on screen. The engine ends on the LAST stashed step's solution. */
async function stashOptimizedSteps(
  set: SetState,
  get: () => AppState,
  out: OptimizeOutput
): Promise<ResultEntry[]> {
  const st = get();
  const steps = st.loadSteps;
  const sm = out.summary;
  const meanPct = Math.round(sm.meanInfill * 100);
  const modeLabel = sm.solid ? "Part Topo" : sm.binary ? "binary" : "graded";
  const goalNote =
    sm.goal === "match" ? " · match" : sm.goal === "strength" ? " · SF target" : "";
  const ep = { ...st.resultEpochs };
  const entries: ResultEntry[] = [];
  for (let i = 0; i < steps.length; i++) {
    const step = steps[i];
    set({ busy: `Evaluating optimized design · ${step.name} (${i + 1}/${steps.length})…` });
    await engine.setBcs(effectiveBcs(st.bcs, step));
    // A step under-constrained in isolation can't be evaluated — skip it rather
    // than discarding the whole optimized roster.
    const report = await engine.check();
    if (!report.ok) {
      appendLog(set, `  ${step.name}: under-constrained on its own — left out of the optimized roster`);
      continue;
    }
    let stats: SolveStats;
    try {
      const r = await engine.solveOptimized();
      stats = r.stats;
    } catch (e) {
      appendLog(set, `  ${step.name}: ${e instanceof Error ? e.message : String(e)} — skipped`);
      continue;
    }
    const rid = resultStashId("optimized", step.id, false);
    await engine.stashResult(rid);
    const cur = get();
    const rows: [string, ProvVal][] = [
      ["Load step", step.name],
      ["Mode", modeLabel + goalNote],
      [sm.solid ? "Retained vol" : "Mean infill", `${meanPct}%`],
    ];
    if (!sm.solid)
      rows.push(["Pattern", st.pattern], ["Levels", levelsLabel(sm)]);
    rows.push(
      ["Material", cur.material.name],
      ["Mesh", meshLabel(cur)],
      [sm.converged ? "Converged" : "Stopped at cap", optRunLabel(sm)]
    );
    entries.push({
      id: rid,
      kind: "optimized",
      loadStepId: step.id,
      loadStepName: step.name,
      label: `Optimized · ${modeLabel} ${meanPct}%`,
      maxDisplacement: stats.maxDisplacement,
      massGrams: sm.massGrams,
      minSf: null,
      converged: stats.converged,
      provTitle: `Optimized ${sm.solid ? "shape" : "infill"} · ${step.name}`,
      provRows: rows,
      epochs: ep,
    });
    appendLog(
      set,
      `  ${step.name}: max |u| ${stats.maxDisplacement.toExponential(2)} mm` +
        (stats.converged ? "" : " — UNCONVERGED")
    );
  }
  return entries;
}

/** Single-step (or single-load) optimize result roster — byte-identical to the
 *  pre-load-step model and old `.filasim` files: one bare `optimized` stash plus
 *  the equal-mass uniform + solid baselines (infill modes), tagged with the sole
 *  (active) load step. */
async function stashOptimizedSingle(set: SetState, get: () => AppState, out: OptimizeOutput) {
  await engine.stashResult("optimized");
  const cur = get();
  const sm = out.summary;
  const meanPct = Math.round(sm.meanInfill * 100);
  const modeLabel = sm.solid ? "Part Topo" : sm.binary ? "binary" : "graded";
  const goalNote =
    sm.goal === "match" ? " · match" : sm.goal === "strength" ? " · SF target" : "";
  const ep = { ...cur.resultEpochs };
  const optStepId = cur.activeLoadStepId;
  const optStepName = activeStep(cur)?.name ?? "Load step";
  const optRows: [string, ProvVal][] = [
    ["Mode", modeLabel + goalNote],
    [sm.solid ? "Retained vol" : "Mean infill", `${meanPct}%`],
  ];
  if (!sm.solid) optRows.push(["Pattern", cur.pattern], ["Levels", levelsLabel(sm)]);
  optRows.push(
    ["Material", cur.material.name],
    ["Mesh", meshLabel(cur)],
    [sm.converged ? "Converged" : "Stopped at cap", optRunLabel(sm)]
  );
  // The budget the run actually optimized for, when the printable floor/cap
  // clamped the requested one — a run setting, so it lives on this card.
  if (Math.abs(sm.targetInfill * 100 - cur.budget) > 0.5)
    optRows.push(["Target clamped", `${Math.round(sm.targetInfill * 100)} %`]);
  // Keep the as-printed baselines AND the §20 settings delivery: both are
  // independent of the design this run produced, so an optimize must not
  // silently delete them.
  const next: ResultEntry[] = get().results.filter(
    (r) => r.kind === "asprinted" || r.kind === "settings"
  );
  next.push({
    id: "optimized",
    kind: "optimized",
    loadStepId: optStepId,
    loadStepName: optStepName,
    label: `Optimized · ${modeLabel} ${meanPct}%`,
    maxDisplacement: sm.maxDisplacement,
    massGrams: sm.massGrams,
    minSf: null,
    converged: sm.converged,
    provTitle: sm.solid ? "Optimized shape" : "Optimized infill",
    provRows: optRows,
    epochs: ep,
  });
  if (sm.hasBaselines) {
    next.push({
      id: "uniform",
      kind: "uniform",
      loadStepId: optStepId,
      loadStepName: optStepName,
      label: `Uniform · equal mass ${meanPct}%`,
      maxDisplacement: sm.uniformMaxDisp ?? sm.maxDisplacement,
      massGrams: sm.massGrams,
      minSf: null,
      converged: true,
      provTitle: "Uniform · equal mass",
      provRows: [
        ["Infill", `${meanPct}% (even)`],
        ["Pattern", cur.pattern],
        ["Material", cur.material.name],
        ["Mesh", meshLabel(cur)],
      ],
      epochs: ep,
    });
    next.push({
      id: "solid",
      kind: "solid",
      loadStepId: optStepId,
      loadStepName: optStepName,
      label: "Solid material",
      maxDisplacement: sm.solidMaxDisp ?? 0,
      massGrams: sm.massSolidGrams,
      minSf: null,
      converged: true,
      provTitle: "Solid material",
      provRows: [
        ["Model", "fully dense E₀"],
        ["Material", cur.material.name],
        ["Mesh", meshLabel(cur)],
      ],
      epochs: ep,
    });
  }
  set({ results: sortResults(next, cur.loadSteps), activeResultId: "optimized" });
}

/** Multi-step optimize result roster (DESIGN §13): the one optimized design
 *  evaluated under EVERY load step (`optimized::stepId`) + a worst-case
 *  envelope, so the viewer's step selector offers them all. The equal-mass
 *  uniform + solid baselines were solved by the optimizer under the PRIMARY
 *  (first included) load only — they're tagged with that step (single-step
 *  kinds, no envelope). Displays the active step's optimized result. */
async function stashOptimizedMultiStep(set: SetState, get: () => AppState, out: OptimizeOutput) {
  const optEntries = await stashOptimizedSteps(set, get, out);
  const cur = get();
  const sm = out.summary;
  const meanPct = Math.round(sm.meanInfill * 100);
  const ep = optEntries[0]?.epochs ?? { ...cur.resultEpochs };
  // The optimizer's primary case = the first INCLUDED step (its baselines belong
  // to that load). Fall back defensively if includes were cleared post-run.
  const included = cur.loadSteps.filter((s) => s.includeInOptimize);
  const primary = included[0] ?? activeStep(cur) ?? cur.loadSteps[0];
  const baseEntries: ResultEntry[] = [];
  if (sm.hasBaselines) {
    baseEntries.push({
      id: "uniform",
      kind: "uniform",
      loadStepId: primary.id,
      loadStepName: primary.name,
      label: `Uniform · equal mass ${meanPct}%`,
      maxDisplacement: sm.uniformMaxDisp ?? sm.maxDisplacement,
      massGrams: sm.massGrams,
      minSf: null,
      converged: true,
      provTitle: "Uniform · equal mass",
      provRows: [
        ["Infill", `${meanPct}% (even)`],
        ["Pattern", cur.pattern],
        ["Material", cur.material.name],
        ["Mesh", meshLabel(cur)],
        ["Load case", primary.name],
      ],
      epochs: ep,
    });
    baseEntries.push({
      id: "solid",
      kind: "solid",
      loadStepId: primary.id,
      loadStepName: primary.name,
      label: "Solid material",
      maxDisplacement: sm.solidMaxDisp ?? 0,
      massGrams: sm.massSolidGrams,
      minSf: null,
      converged: true,
      provTitle: "Solid material",
      provRows: [
        ["Model", "fully dense E₀"],
        ["Material", cur.material.name],
        ["Mesh", meshLabel(cur)],
        ["Load case", primary.name],
      ],
      epochs: ep,
    });
  }
  const kept = cur.results.filter((r) => r.kind === "asprinted" || r.kind === "settings");
  const roster = withEnvelope(
    sortResults([...kept, ...optEntries, ...baseEntries], cur.loadSteps),
    cur.loadSteps
  );
  // Show the ACTIVE step's optimized result (fall back to the first stashed).
  // Activating it makes its displacements the live deform buffer; the view is
  // still on "infill", so this just primes the result/deformed views.
  const activeRid = resultStashId("optimized", cur.activeLoadStepId, false);
  const showId = optEntries.some((e) => e.id === activeRid)
    ? activeRid
    : optEntries[0]?.id ?? "optimized";
  let disp = out.displacements;
  if (optEntries.length) {
    try {
      disp = await engine.activateResult(showId);
    } catch {
      // keep the optimizer's primary displacements
    }
  }
  session.invalidateSolution();
  set({ results: roster, activeResultId: showId, busy: null });
  sceneEvents.onDisplacements?.(disp, { maxDisplacement: referenceMaxDisp(roster) });
}

// ---- project (.filasim) save / load ----

const PROJECT_SCHEMA = 1;
const APP_VERSION = "0.1.0";

/** The session settings a project round-trips. The per-browser library stays
 *  separate; the project embeds the VALUES it used so it opens identically
 *  on any machine. */
function collectSettings(s: AppState) {
  return {
    segAngle: s.segAngle,
    segSource: s.segSource,
    material: s.material,
    materials: s.materials,
    curves: s.curves,
    levelSettings: s.levelSettings,
    resolution: s.resolution,
    customH: s.customH,
    pattern: s.pattern,
    perimeters: s.perimeters,
    lineWidth: s.lineWidth,
    topBottomLayers: s.topBottomLayers,
    layerHeight: s.layerHeight,
    printInfill: s.printInfill,
    snapVoxel: s.snapVoxel,
    compositeSkin: s.compositeSkin,
    anisotropicInfill: s.anisotropicInfill,
    smoothStress: s.smoothStress,
    materialStress: s.materialStress,
    surfaceRecovery: s.surfaceRecovery,
    analyzeMode: s.analyzeMode,
    buildBedTemp: s.buildBedTemp,
    buildChamberTemp: s.buildChamberTemp,
    budget: s.budget,
    smoothIters: s.smoothIters,
    nBins: s.nBins,
    minMemberMm: s.minMemberMm,
    goal: s.goal,
    sfTarget: s.sfTarget,
    sfMeasure: s.sfMeasure,
    settingsSfTarget: s.settingsSfTarget,
    optMode: s.optMode,
    retainBc: s.retainBc,
    selfSupport: s.selfSupport,
    overhangDeg: s.overhangDeg,
    symOn: s.symOn,
    symNormal: s.symNormal,
    symC: s.symC,
    solidPattern: s.solidPattern,
    exportSlicer: s.exportSlicer,
    densityThreshold: s.densityThreshold,
    resultSurface: s.resultSurface,
  };
}
type ProjectSettings = ReturnType<typeof collectSettings>;

/** On-disk load step. Overrides are keyed by the BC's INDEX in `bcs` (ids are
 *  reassigned on load), so the keys survive the re-id. See DESIGN §13. */
interface SerializedLoadStep {
  /** Stable step id (additive — absent in pre-feature files). Persisted so a
   *  saved per-step result's `kind::stepId` key still resolves after reload. */
  id?: string;
  name: string;
  includeInOptimize: boolean;
  weight: number;
  overrides: Record<number, LoadStepOverride>;
}

interface ProjectManifest {
  app: string;
  schemaVersion: number;
  appVersion: string;
  fileName: string;
  /** Cumulative orientation transform (12 numbers) to replay on the re-import. */
  transform: number[];
  settings: ProjectSettings;
  /** STEP models only (DESIGN §18 M2): meshStep version + tessellation opts
   *  + file hash of the embedded model. OPTIONAL & additive like loadSteps —
   *  absent for STL/3MF projects and files saved before this feature. */
  step?: StepManifestInfo | null;
  /** Assembly component list, STEP only: solid ENTITY ids of the ACTIVE
   *  bodies when some are deactivated (absent = all active). The embedded
   *  .step holds the full assembly, so reopen must re-apply this filter —
   *  the saved BC triangle indices belong to the FILTERED mesh. OPTIONAL &
   *  additive. (STL/3MF projects embed the already-filtered mesh instead.) */
  activeBodies?: number[] | null;
  /** `faceIds` (STEP entity record numbers) is set when the selection is
   *  exactly a union of CAD faces — the durable identity that survives a
   *  meshStep upgrade; `tris` stays authoritative while the version matches
   *  (brush/partial selections have only `tris`). */
  bcs: (Omit<Bc, "tris"> & { tris: number[]; faceIds?: number[] | null })[];
  /** FEA load steps (DESIGN §13). OPTIONAL & additive: absent in v1 files and
   *  files saved before this feature → the loader synthesizes a single step,
   *  so the schema version does NOT bump and old/new builds interoperate. */
  loadSteps?: SerializedLoadStep[];
  optSummary: OptSummary | null;
  /** Margin-of-safety trio for the dock. OPTIONAL & additive (absent in files
   *  saved before the feature — the dock just hides the card). */
  optMinSf?: OptMinSf | null;
  regionInfos: { density: number }[];
  /** Result roster (metadata only; the buffers live in results/*.f32). Null
   *  when results were excluded from the save. */
  results: ResultEntry[] | null;
  activeResultId: string | null;
}

/** Load steps → on-disk form: re-key each override by the BC's index (ids are
 *  reassigned on load) and drop overrides for BCs that no longer exist. */
function serializeLoadSteps(bcs: Bc[], steps: LoadStep[]): SerializedLoadStep[] {
  const index = new Map(bcs.map((b, i) => [b.id, i]));
  return steps.map((s) => ({
    id: s.id,
    name: s.name,
    includeInOptimize: s.includeInOptimize,
    weight: s.weight,
    overrides: Object.fromEntries(
      Object.entries(s.overrides).flatMap(([bcId, ov]) => {
        const i = index.get(bcId);
        return i === undefined ? [] : [[i, ov] as [number, LoadStepOverride]];
      })
    ),
  }));
}

/** On-disk load steps → runtime, remapping override keys from BC index back to
 *  the freshly-assigned BC ids. Absent/empty `serialized` (v1 or pre-feature
 *  files) synthesizes a single default step over `bcs`. */
function deserializeLoadSteps(bcs: Bc[], serialized: SerializedLoadStep[] | undefined): LoadStep[] {
  if (!serialized || serialized.length === 0) return [makeLoadStep("Load step 1")];
  // Keep saved step ids verbatim (so per-step result keys still resolve), and
  // advance the counter past them so later new steps can't collide.
  for (const s of serialized) {
    const n = s.id && /^ls(\d+)$/.exec(s.id);
    if (n) stepCounter = Math.max(stepCounter, Number(n[1]));
  }
  return serialized.map((s) => ({
    id: s.id ?? `ls${++stepCounter}`,
    name: s.name,
    includeInOptimize: s.includeInOptimize ?? true,
    weight: s.weight ?? 1,
    overrides: Object.fromEntries(
      Object.entries(s.overrides ?? {}).flatMap(([idx, ov]) => {
        const id = bcs[Number(idx)]?.id;
        return id === undefined ? [] : [[id, ov] as [string, LoadStepOverride]];
      })
    ),
  }));
}

/** Model or resolution changed: the voxel grid (and its display mesh) is stale. */
function invalidateGrid(set: (p: Partial<AppState>) => void, get: () => AppState) {
  set({ voxelInfo: null, voxelMeshReady: false });
  sceneEvents.onVoxelMesh?.(null, null);
  if (get().viewMode === "mesh") {
    set({ viewMode: "setup" });
    sceneEvents.onViewState?.("setup", get().deformScale);
  }
}

function download(bytes: Uint8Array, filename: string, mime: string) {
  const blob = new Blob([bytes.slice()], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 5000);
}

const initialStep = makeLoadStep("Load step 1");

export const useStore = create<AppState>((set, get) => ({
  activeStep: 1,
  fileName: null,
  model: null,
  segAngle: 10,
  segSource: "angle",
  tool: "orbit",
  brushRadius: 3,
  bcs: [],
  activeBcId: null,
  loadSteps: [initialStep],
  activeLoadStepId: initialStep.id,
  material: initialSettings.materials[0],
  materials: initialSettings.materials,
  // Mirror of the active set's curve (§24); falls back to the legacy value
  // only in the null-active "project values" state.
  curves: (() => {
    const act = initialLibrary.sets.find((s) => s.id === initialLibrary.activeSetId);
    return act ? mirrorCurves(act) : initialSettings.curves;
  })(),
  propertySets: initialLibrary.sets,
  activeSetId: initialLibrary.activeSetId,
  propsManagerOpen: false,
  materialsManagerOpen: false,
  resolution: "preview",
  customH: 0,
  budget: 30,
  pattern: "cubic",
  perimeters: 2,
  lineWidth: 0.45,
  topBottomLayers: 5,
  layerHeight: 0.2,
  printInfill: 25,
  snapVoxel: true,
  compositeSkin: true,
  anisotropicInfill: true,
  analyzeMode: "printed",
  analysisType: "static",
  modalModeCount: 6,
  freeFree: false,
  appMode: "optimize",
  buildState: "released",
  buildBedTemp: 60,
  buildChamberTemp: 25,
  buildProgress: null,
  buildResult: null,
  printedStats: null,
  meshDensity: false,
  strainView: false,
  strainLayer: 0,
  strainLayerMax: 0,
  strainPeakMPa: 0,
  smoothStress: true,
  layerShear: true,
  materialStress: true,
  surfaceRecovery: false,
  bandedContour: false,
  bandCount: CONTOUR_BANDS,
  colorSteps: CONTOUR_BANDS,
  smoothIters: 15,
  nBins: 3,
  minMemberMm: null, // auto = 4× line width
  goal: "budget",
  sfTarget: 2,
  sfMeasure: "both",
  symOn: false,
  symNormal: [1, 0, 0],
  symC: 0,
  optMode: "graded",
  retainBc: true,
  selfSupport: false,
  overhangDeg: 45,
  solidPattern: "rectilinear",
  levelSettings: initialSettings.levels,
  busy: null,
  importingStep: false,
  error: null,
  notice: null,
  gapAlert: null,
  gapShown: null,
  check: null,
  stats: null,
  hasResult: false,
  optProgress: null,
  optSummary: null,
  optMinSf: null,
  orientSweep: null,
  orientProgress: null,
  orientSel: null,
  settingsSweep: null,
  settingsProgress: null,
  settingsLive: null,
  settingsSfTarget: 2.0,
  settingsApplied: null,
  criterionViewPrev: null,
  refine: null,
  refineOffer: null,
  refinePrevDeform: null,
  refineLegend: null,
  results: [],
  activeResultId: null,
  resultEpochs: { ...ZERO_EPOCHS },
  viewMode: "setup",
  wireframe: false,
  smoothShading: false,
  featureEdges: true,
  cadColors: true,
  edgeAngle: 20,
  deformScale: 1,
  animateDeformed: false,
  autoScale: 1,
  voxelInfo: null,
  voxelMeshReady: false,
  settingsOpen: false,
  loadStepsOpen: false,
  imprintOpen: false,
  supportOpen: false,
  disclaimerOpen: !disclaimerSkippedInit(),
  disclaimerSkipped: disclaimerSkippedInit(),
  sampleSkipped: sampleSkippedInit(),
  isSample: false,
  unitPrefs: initialUnitPrefs,
  unitsOpen: false,
  unitRev: 0,
  importUnit: initialImportPrefs.unit,
  askImportUnit: initialImportPrefs.ask,
  pendingImport: null,
  stepInfo: null,
  bodies: [],
  bodyTree: null,
  bodiesPending: false,
  regionInfos: [],
  regionVisible: [],
  densityThreshold: 0,
  exportSlicer: "orca",
  resultField: "u",
  resultSurface: "stl",
  fieldRange: null,
  reactionForces: null,
  reactionPrevDeform: null,
  legendMin: null,
  legendMax: null,
  showExtremes: false,
  sectionOn: false,
  logOpen: false,
  logLines: [],
  optSeries: [],
  solveResiduals: [],
  solveTol: 0,

  setActiveStep(n) {
    const maxStep = get().appMode === "buildsim" ? 4 : 6;
    const target = Math.min(maxStep, Math.max(1, Math.round(n)));
    // Deferred component toggles apply on LEAVING the Model step — one
    // rebuild for the whole batch instead of one per checkbox.
    if (get().activeStep === 1 && target !== 1 && get().bodiesPending) {
      if (!get().applyPendingBodies()) {
        set({ error: "All components are suppressed — unsuppress at least one to continue." });
        return;
      }
    }
    set({ activeStep: target });
    // The symmetry plane is an Optimize-step editing aid — hide it elsewhere.
    pushSymmetry(get);
  },

  async loadFile(name, bytes, unitId, sampleCache) {
    const isStl = /\.stl$/i.test(name);
    // STL is unitless → prompt for the import unit (unless "don't ask again").
    // 3MF/STEP carry their own units, so never prompt and never rescale here.
    if (isStl && unitId === undefined && get().askImportUnit) {
      set({ pendingImport: { name, bytes } });
      return;
    }
    const useUnit = unitId ?? (isStl ? get().importUnit : "mm");
    set({ busy: "Parsing & segmenting…", error: null, notice: null });
    try {
      const cleanName = name.replace(/\.(stl|3mf|step|stp)$/i, "");
      let stepNotices: string[] = [];
      let model: LoadedModelData;
      let stepInfo: AppState["stepInfo"] = null;
      let stepCache: AssemblyCacheStep | null = null;
      let stepBodyNames: (string | null)[] = [];
      let stepTree: AssemblyTreeNode | null = null;
      if (isStepName(name)) {
        // STEP tessellates in the meshStep worker (DESIGN §18); the engine
        // gets the finished mesh + CAD-face ids, plus the ORIGINAL bytes so
        // project save embeds the .step verbatim.
        const imp = await importStepWithProgress(bytes, set, undefined, sampleCache);
        stepNotices = stepImportNotices(imp);
        appendLog(
          set,
          `STEP converted by meshStep ${imp.meshstepVersion} — ${imp.faceEntityIds.length} CAD faces, ` +
            `${imp.stats.solids} solid${imp.stats.solids === 1 ? "" : "s"}, deviation ${imp.opts.surfaceDeviation} mm, max edge ${imp.opts.maxEdge} mm` +
            (imp.fromCache ? " (pre-tessellated cache)" : "")
        );
        set({ busy: "Segmenting…" });
        // Copies for the assembly cache — loadMesh TRANSFERS its arguments,
        // and a body toggle later needs the full source model back.
        stepCache = {
          positions: imp.positions.slice(),
          indices: imp.indices.slice(),
          faceOfTri: imp.faceOfTri.slice(),
          solidOfTri: imp.solidOfTri.slice(),
          solidEntityIds: imp.solidEntityIds,
          bytes: bytes.slice(0),
          faceColorIdx: imp.faceColorIdx,
          palette: imp.palette,
          openSolids: imp.openSolids,
        };
        stepBodyNames = imp.solidNames;
        stepTree = imp.structure;
        model = await engine.loadMesh(
          imp.positions,
          imp.indices,
          imp.faceOfTri,
          imp.solidOfTri,
          bytes,
          cleanName
        );
        // Selection identity for project save (DESIGN §18 M2). The reply's
        // patchIds ARE the load-time CAD segmentation (STEP default) — copy
        // them before the live segSource can diverge.
        const cadPatchIds = model.patchIds.slice();
        stepInfo = {
          meshstepVersion: imp.meshstepVersion,
          opts: imp.opts,
          sha256: imp.sha256,
          cadPatchIds,
          faceEntityIds: imp.faceEntityIds,
          faces: imp.faces,
          toWorld: IDENTITY_TRANSFORM.slice(),
          cadTriColors: cadTriangleColors(cadPatchIds, imp.faceColorIdx, imp.palette),
          featureEdges: imp.featureEdges,
          featureEdgeFaces: imp.featureEdgeFaces,
        };
      } else {
        model = await engine.load(bytes, cleanName);
      }
      // One-time bake to canonical mm: scale the geometry by mm-per-import-unit
      // (e.g. inch → ×25.4). After this the model is canonical; the display unit
      // never reinterprets it (units-design §8).
      const f = convertUnitToCanonical(1, "length", useUnit);
      if (Math.abs(f - 1) > 1e-9) {
        const out = await engine.transform([f, 0, 0, 0, f, 0, 0, 0, f, 0, 0, 0]);
        model = { ...model, positions: out.positions, bbox: out.bbox as LoadedModel["bbox"] };
      }
      // Land every fresh import centered on the build grid: center the XY
      // footprint over the plate origin and seat the part on the plate
      // (z-min → 0). Mirrors the auto-seat that rotate / place-on-face do.
      {
        const cx = (model.bbox[0] + model.bbox[3]) / 2;
        const cy = (model.bbox[1] + model.bbox[4]) / 2;
        const dz = model.bbox[2];
        if (Math.abs(cx) > 1e-6 || Math.abs(cy) > 1e-6 || Math.abs(dz) > 1e-6) {
          const m = [1, 0, 0, 0, 1, 0, 0, 0, 1, -cx, -cy, -dz];
          const out = await engine.transform(m);
          model = { ...model, positions: out.positions, bbox: out.bbox as LoadedModel["bbox"] };
          if (stepInfo) stepInfo = { ...stepInfo, toWorld: composeTransform(m, stepInfo.toWorld) };
        }
      }
      const m = get().material;
      await engine.setMaterial(m.e0, m.nu, m.density, m.strength, m.strengthZ, m.shearStrengthZ);
      await pushResolution(get);
      // A fresh wasm Model defaults to snap off; push the current setting.
      // (Inline, not pushSnap: the store's `model` isn't set yet.)
      await engine.setSnapWall(
        get().snapVoxel && !isIsotropic(get().material)
          ? get().perimeters * get().lineWidth
          : 0
      );
      await engine.setCompositeSkin(get().compositeSkin);
      await engine.setSmoothStress(get().smoothStress);
      await engine.setMaterialStress(get().materialStress);
      await engine.setSurfaceRecovery(get().surfaceRecovery);
      await engine.setLayerShear(get().layerShear);
      const freshStep = makeLoadStep("Load step 1");
      set({
        fileName: name,
        model,
        stepInfo,
        // Any load lands here — loadSampleModel re-flags after its BCs apply.
        isSample: false,
        // STEP arrives already segmented by its BREP faces (Model::new default),
        // so reflect that; STL/3MF use the crease-angle slider.
        segSource: model.hasCadFaces ? "cad" : "angle",
        // Land on the Model step so the print orientation can be set first;
        // supports & loads (fresh for every model) come next.
        activeStep: 1,
        bcs: [],
        activeBcId: null,
        loadSteps: [freshStep],
        activeLoadStepId: freshStep.id,
        tool: "orbit",
        symOn: false,
        check: null,
        stats: null,
        hasResult: false,
        optSummary: null,
        optMinSf: null,
        results: [],
        activeResultId: null,
        resultEpochs: { ...ZERO_EPOCHS },
        optProgress: null,
        viewMode: "setup",
        voxelInfo: null,
        voxelMeshReady: false,
        autoScale: 1,
        bodies: [],
        bodyTree: null,
        bodiesPending: false,
        regionInfos: [],
        regionVisible: [],
        densityThreshold: 0,
        resultField: "u",
        fieldRange: null,
        legendMin: null,
        legendMax: null,
        busy: null,
        notice:
          [
            // STEP conversion health first — it decides whether the numbers
            // downstream can be trusted at all (DESIGN §18 dec. 7).
            ...stepNotices,
            // 3MF only: import keeps the largest mesh object (STEP keeps all
            // shells, so its shell count must not trigger this message).
            /\.3mf$/i.test(name) && model.meshObjects > 1
              ? "3MF contained multiple meshes — analyzing the largest body only."
              : null,
            model.bodyCount > 1
              ? `Part contains ${model.bodyCount} separate bodies. filaSim cannot connect separate bodies — they only fuse where gaps are smaller than the voxel size. Merge them in CAD if they should act as one part.`
              : null,
          ]
            .filter(Boolean)
            .join(" ") || null,
      });
      session.invalidateSolution();
      // Clear stale overlays BEFORE the model swap so nothing survives even
      // if a later step fails.
      sceneEvents.onScalarField?.(null);
      sceneEvents.onBcsChanged?.([], null);
      sceneEvents.onDisplacements?.(null, null);
      sceneEvents.onVertexDensity?.(null);
      sceneEvents.onRegions?.(null);
      sceneEvents.onAnimateMode?.(null);
      sceneEvents.onVoxelMesh?.(null, null);
      sceneEvents.onGapCells?.(null, 0);
      set({ gapAlert: null, gapShown: null });
      sceneEvents.onOptShape?.(null, null);
      sceneEvents.onModelLoaded?.(model);
      // CAD colors + exact CAD edges ride separately from the model payload.
      sceneEvents.onCadColors?.(get().cadColors ? (stepInfo?.cadTriColors ?? null) : null);
      void pushEdgeTopology(get);
      sceneEvents.onViewState?.("setup", get().deformScale);
      pushSymmetry(get); // hide a previous model's symmetry plane
      // Assembly component list (multi-body models) — needs the final pose,
      // so it runs after every load-time transform.
      await initAssembly(
        set,
        get,
        stepCache
          ? { kind: "step", name, step: stepCache, names: stepBodyNames, tree: stepTree }
          : { kind: "mesh", name }
      );
      const [bx, by, bz] = [
        model.bbox[3] - model.bbox[0],
        model.bbox[4] - model.bbox[1],
        model.bbox[5] - model.bbox[2],
      ];
      appendLog(
        set,
        `Loaded "${name}" — ${model.triCount.toLocaleString()} display triangles, bbox ${bx.toFixed(1)}×${by.toFixed(1)}×${bz.toFixed(1)} mm`
      );
      if (model.bodyCount > 1) {
        appendLog(
          set,
          `  ${model.bodyCount} separate bodies — not connected in the simulation (bodies only fuse across sub-voxel gaps)`
        );
      }
    } catch (e) {
      const emsg = e instanceof Error ? e.message : String(e);
      // A cancelled STEP conversion is the user's Stop, not an error.
      set({ busy: null, error: /cancelled/i.test(emsg) ? null : emsg });
    }
  },

  async loadSampleModel() {
    if (sampleLoadRequested) return;
    sampleLoadRequested = true;
    if (get().model || get().busy || get().pendingImport) return;
    let stepBytes: ArrayBuffer;
    let cache: ArrayBuffer | undefined;
    try {
      const [stepRes, meshRes] = await Promise.all([
        fetch(sampleUrl(SAMPLE_FILE)),
        fetch(sampleUrl(SAMPLE_MESH)),
      ]);
      if (!stepRes.ok) return; // assets not deployed — keep the drop zone
      stepBytes = await stepRes.arrayBuffer();
      // SPA hosting serves index.html with a 200 for MISSING paths (the
      // Cloudflare `single-page-application` fallback), so `ok` alone proves
      // nothing: sniff the ISO-10303 header before trusting the bytes.
      if (!looksLikeStep(stepBytes)) return;
      // A missing mesh cache is fine: the worker tessellates live instead.
      cache = meshRes.ok ? await meshRes.arrayBuffer() : undefined;
    } catch {
      return; // offline/dev without assets — silently keep the empty state
    }
    // A user drop may have won the race while the sample was downloading.
    if (get().model || get().busy || get().pendingImport) return;
    await get().loadFile(SAMPLE_FILE, stepBytes, undefined, cache);
    const st = get();
    if (st.fileName !== SAMPLE_FILE || !st.model || !st.stepInfo) return;
    // Canned loads bind by CAD-face ENTITY ID (stable for these exact bytes);
    // an id that no longer resolves means the asset pair is inconsistent —
    // ship the bare model rather than a half-rigged setup.
    const bcs: Bc[] = [];
    for (const spec of SAMPLE_BCS) {
      const tris = trisForFaceIds(spec.faceIds, st.stepInfo.cadPatchIds, st.stepInfo.faceEntityIds);
      if (tris.length === 0) return;
      bcs.push({ ...spec.bc, id: `bc${++bcCounter}`, tris });
    }
    // Stay on Model (the normal first-run flow starts with orientation); the
    // load glyphs are visible in the viewport regardless of station.
    set({ bcs, activeBcId: null, activeStep: 1, notice: SAMPLE_NOTICE, isSample: true });
    await pushBcs(get);
    pushBcGlyphs(get, null);
  },

  confirmImport(unitId, remember) {
    const p = get().pendingImport;
    const ask = remember ? false : get().askImportUnit;
    set({ pendingImport: null, importUnit: unitId, askImportUnit: ask });
    saveImportPrefs(unitId, ask);
    if (p) void get().loadFile(p.name, p.bytes, unitId);
  },

  cancelImport() {
    set({ pendingImport: null });
  },

  setAskImportUnit(on) {
    set({ askImportUnit: on });
    saveImportPrefs(get().importUnit, on);
  },

  async rescaleModel(factor) {
    if (!get().model || get().busy || !(factor > 0) || Math.abs(factor - 1) < 1e-9) return;
    // Pure uniform scale about the bbox center, then re-seat on the plate.
    await transformModel(set, get, [factor, 0, 0, 0, factor, 0, 0, 0, factor]);
  },

  async setSegAngle(angle) {
    // Adjusting the crease angle implies the dihedral source.
    set({ segAngle: angle, segSource: "angle" });
    if (!get().model) return;
    set({ busy: "Re-segmenting…" });
    try {
      const { patchIds, patchCount } = await engine.resegment(angle);
      const model = get().model!;
      set({ model: { ...model, patchIds, patchCount }, busy: null });
      sceneEvents.onPatchIdsChanged?.(patchIds);
    } catch (e) {
      set({ busy: null, error: e instanceof Error ? e.message : String(e) });
    }
  },

  async setSegSource(src) {
    set({ segSource: src });
    if (!get().model) return;
    set({ busy: src === "cad" ? "Loading CAD faces…" : "Re-segmenting…" });
    try {
      const { patchIds, patchCount } =
        src === "cad" ? await engine.useCadFaces() : await engine.resegment(get().segAngle);
      const model = get().model!;
      set({ model: { ...model, patchIds, patchCount }, busy: null });
      sceneEvents.onPatchIdsChanged?.(patchIds);
    } catch (e) {
      set({ busy: null, error: e instanceof Error ? e.message : String(e) });
    }
  },

  setBodyActive(index, on) {
    get().setBodiesActive([index], on);
  },

  setBodiesActive(indexes, on) {
    const cache = assemblyCache;
    if (!cache || get().busy) return;
    const rows = get().bodies;
    const idx = new Set(indexes.filter((i) => rows[i] && rows[i].active !== on));
    if (idx.size === 0) return;
    const next = rows.map((b, i) => (idx.has(i) ? { ...b, active: on } : b));
    const mask = next.map((b) => b.active);
    // DEFERRED: no engine rebuild here (it is expensive) — just hide the
    // suppressed bodies in the viewport. applyPendingBodies runs the real
    // rebuild when the user leaves the Model step.
    sceneEvents.onBodyHighlight?.(null);
    sceneEvents.onBodyGhost?.(null);
    set({
      bodies: next,
      bodiesPending: mask.some((a, i) => a !== cache.activeMask[i]),
    });
    void pushPendingHide(get);
  },

  applyPendingBodies() {
    const cache = assemblyCache;
    if (!cache || !get().bodiesPending) return true;
    const mask = get().bodies.map((b) => b.active);
    if (!mask.some(Boolean)) return false; // nothing left to analyze
    set({ bodiesPending: false });
    // Fire-and-forget: the busy overlay covers the rebuild; the fresh mesh
    // replaces the collapsed-triangle preview when it lands.
    void applyActiveSet(set, get, mask);
    return true;
  },

  setBodyHover(index) {
    get().setBodyHoverIds(index === null ? null : [index]);
  },

  setBodyHoverIds(indexes) {
    const cache = assemblyCache;
    if (!cache || !indexes || indexes.length === 0) {
      sceneEvents.onBodyHighlight?.(null);
      sceneEvents.onBodyGhost?.(null);
      return;
    }
    const rows = get().bodies;
    // Active bodies tint in place; SUPPRESSED ones (collapsed or absent in
    // the display mesh) show as a translucent ghost from the cached source.
    const active = new Set(indexes.filter((i) => rows[i]?.active));
    const ghost = new Set(indexes.filter((i) => rows[i] && !rows[i].active));
    if (active.size > 0) {
      const tris: number[] = [];
      forEachDisplayBody(cache, get, (t, body) => {
        if (active.has(body)) tris.push(t);
      });
      sceneEvents.onBodyHighlight?.(tris.length ? Uint32Array.from(tris) : null);
    } else {
      sceneEvents.onBodyHighlight?.(null);
    }
    sceneEvents.onBodyGhost?.(ghost.size > 0 ? bodyGhostSoup(cache, get, ghost) : null);
  },

  setTool(tool) {
    set({ tool });
  },

  async rotateModel(axis) {
    // +5° about the world axis, applied about the part's bbox center.
    const rad = (5 * Math.PI) / 180;
    const c = Math.cos(rad);
    const sn = Math.sin(rad);
    const R: Record<"x" | "y" | "z", number[]> = {
      x: [1, 0, 0, 0, c, -sn, 0, sn, c],
      y: [c, 0, sn, 0, 1, 0, -sn, 0, c],
      z: [c, -sn, 0, sn, c, 0, 0, 0, 1],
    };
    appendLog(set, `Rotate +5° about ${axis.toUpperCase()} — results reset`);
    await transformModel(set, get, R[axis]);
  },

  async applyPlaceOnFace(normal) {
    set({ tool: "orbit" }); // disarm: one click places
    // Rotation taking the clicked face's outward normal to −Z (build plate).
    const [ax, ay, az] = normal;
    const dot = -az; // n · (0,0,−1)
    let R: number[];
    if (dot > 1 - 1e-9) {
      R = [1, 0, 0, 0, 1, 0, 0, 0, 1]; // already facing down — just seat
    } else if (dot < -1 + 1e-9) {
      R = [1, 0, 0, 0, -1, 0, 0, 0, -1]; // 180° about X
    } else {
      // Rodrigues about k = n × (0,0,−1) (normalized), angle = acos(dot).
      let kx = -ay;
      let ky = ax;
      const kz = 0;
      const kl = Math.hypot(kx, ky) || 1;
      kx /= kl;
      ky /= kl;
      const c = dot;
      const s = Math.sqrt(Math.max(0, 1 - c * c));
      const t = 1 - c;
      R = [
        c + kx * kx * t, kx * ky * t - kz * s, kx * kz * t + ky * s,
        ky * kx * t + kz * s, c + ky * ky * t, ky * kz * t - kx * s,
        kz * kx * t - ky * s, kz * ky * t + kx * s, c + kz * kz * t,
      ];
    }
    appendLog(set, "Place on face: clicked surface becomes the build plate (Z−) — results reset");
    await transformModel(set, get, R);
  },

  toggleSymmetry() {
    const on = !get().symOn;
    set({ symOn: on });
    markResultsStale(set, get, "opt");
    if (on) get().centerSymmetry();
    else pushSymmetry(get);
  },
  setSymAxis(axis) {
    set({
      symNormal: [axis === "x" ? 1 : 0, axis === "y" ? 1 : 0, axis === "z" ? 1 : 0],
    });
    markResultsStale(set, get, "opt");
    get().centerSymmetry(); // re-anchor: c along the old normal is meaningless
  },
  centerSymmetry() {
    const m = get().model;
    if (m) {
      const b = m.bbox;
      const n = get().symNormal;
      const c =
        n[0] * ((b[0] + b[3]) / 2) + n[1] * ((b[1] + b[4]) / 2) + n[2] * ((b[2] + b[5]) / 2);
      set({ symC: Math.round(c * 100) / 100 });
    }
    // Editing the plane from a result/mesh view: jump back to the setup
    // view, where the plane is actually shown and editable.
    if (get().symOn && get().viewMode !== "setup") void get().setViewMode("setup");
    pushSymmetry(get);
  },
  onSymmetryPlaneMoved(normal, c) {
    // The scene already moved the plane — just mirror the values.
    set({ symNormal: normal, symC: Math.round(c * 100) / 100 });
    markResultsStale(set, get, "opt");
  },

  setBrushRadius(r) {
    set({ brushRadius: r });
  },

  addBc(kind) {
    dropUnassignedBc(set, get, null);
    // Auto-name "Force 1", "Force 2", … per kind so steps/tables read clearly.
    const nOfKind = get().bcs.filter((b) => b.kind === kind).length;
    const bc: Bc = {
      id: `bc${++bcCounter}`,
      kind,
      name: `${BC_KIND_NAME[kind]} ${nOfKind + 1}`,
      tris: new Uint32Array(0),
      // Bearing reuses the force fields (its push vector); a force load and a
      // bearing load both default to a 10 N downward load.
      force: kind === "force" || kind === "bearing" ? [0, 0, -10] : undefined,
      pressure: kind === "pressure" ? 0.1 : undefined,
      // ~printed-plastic mount; bolted-to-steel would be >= 5000 (≈ fixed).
      stiffness: kind === "elastic" ? 100 : undefined,
      // Displacement support: roller locking the vertical (Z) axis by default,
      // prescribed value 0 (a classic pin-to-zero until the user sets a value).
      axes: kind === "displacement" ? [false, false, true] : undefined,
      disp: kind === "displacement" ? [0, 0, 0] : undefined,
      // Cylindrical support: journal-bearing default — radial + axial held,
      // tangential free (the part can still turn in the bore).
      cylDof: kind === "cylindrical" ? [true, false, true] : undefined,
      // Force: default to DIRECTION mode — the direction auto-tracks the
      // selection's average normal (forceDirAuto) and the magnitude is 10 N,
      // which is what most users want (push/pull on a face). Switch to
      // components to edit Fx/Fy/Fz directly.
      forceMode: kind === "force" ? "direction" : kind === "bearing" ? "direction" : undefined,
      forceDir: kind === "force" || kind === "bearing" ? [0, 0, -1] : undefined,
      forceMag: kind === "force" || kind === "bearing" ? 10 : undefined,
      // Force auto-tracks the surface normal; a bearing push direction is set by
      // the user (which way the pin presses), so it does NOT auto-track.
      forceDirAuto: kind === "force" ? true : kind === "bearing" ? false : undefined,
      // Both cylinder-bound kinds cache their fit (the bearing's cosine
      // distribution, the support's local radial/tangential/axial frame).
      cyl: kind === "bearing" || kind === "cylindrical" ? null : undefined,
      // Moment: default to a 100 N·mm couple about +Z, components mode.
      moment: kind === "moment" ? [0, 0, 100] : undefined,
      momentMode: kind === "moment" ? "components" : undefined,
      momentDir: kind === "moment" ? [0, 0, 1] : undefined,
      momentMag: kind === "moment" ? 100 : undefined,
      // Acceleration: selection-less; default 1 g straight down (−Z), direction
      // mode with the "1 g ↓" preset already applied (DESIGN §16 dec. 2).
      accel: kind === "accel" ? [0, 0, -ONE_G_MMS2] : undefined,
      accelMode: kind === "accel" ? "direction" : undefined,
      accelDir: kind === "accel" ? [0, 0, -1] : undefined,
      accelMag: kind === "accel" ? ONE_G_MMS2 : undefined,
      // Point mass: a 100 g component; its CG snaps to the selected patch's
      // area-weighted centroid on first selection (updateBcTris). Deformable
      // (load-only) by default — the schema carries "rigid" for a later milestone.
      massGrams: kind === "mass" ? 100 : undefined,
      point: kind === "mass" ? [0, 0, 0] : undefined,
      behavior: kind === "mass" ? "deformable" : undefined,
    };
    set({ bcs: [...get().bcs, bc], activeBcId: bc.id, tool: "select" });
    // Acceleration is a whole-body field (DESIGN §16 dec. 2) — legitimately
    // selection-less, so it is never a candidate for dropUnassignedBc.
    pristineBcId = kind === "accel" ? null : bc.id;
    markResultsStale(set, get, "loads");
    pushBcGlyphs(get, bc.id);
  },

  removeBc(id) {
    set({
      bcs: get().bcs.filter((b) => b.id !== id),
      activeBcId: get().activeBcId === id ? null : get().activeBcId,
      // Drop any per-step overrides that referenced the removed BC.
      loadSteps: get().loadSteps.map((s) =>
        id in s.overrides
          ? { ...s, overrides: Object.fromEntries(Object.entries(s.overrides).filter(([k]) => k !== id)) }
          : s
      ),
    });
    if (get().bcs.length === 0) set({ tool: "orbit" });
    markResultsStale(set, get, "loads");
    pushBcGlyphs(get);
    void pushBcs(get);
  },

  setActiveBc(id) {
    dropUnassignedBc(set, get, id);
    set({ activeBcId: id });
    if (id === null) set({ tool: "orbit" });
    pushBcGlyphs(get, id);
  },

  setBcName(id, name) {
    set({ bcs: get().bcs.map((b) => (b.id === id ? { ...b, name } : b)) });
  },

  updateBcTris(id, tris) {
    const positions = get().model?.positions;
    const target = get().bcs.find((b) => b.id === id);
    const prevTris = target?.tris ?? new Uint32Array(0);
    // Bearing loads and cylindrical supports must sit on a cylindrical surface.
    // Validate synchronously (instant feedback, no worker round-trip) and
    // HARD-BLOCK a non-cylindrical pick by reverting to the previous selection.
    let cylPatch: Partial<Bc> | null = null;
    if (target?.kind === "bearing" || target?.kind === "cylindrical") {
      if (tris.length === 0) {
        cylPatch = { tris, cyl: null, cylError: undefined };
      } else {
        // STEP models: a whole-CAD-face cylindrical selection carries its
        // EXACT analytic axis/radius — use it instead of the least-squares
        // fit (short or partial bores fit noisily). Import-frame values are
        // composed into the current orientation via stepInfo.toWorld
        // (DESIGN §18 M3). Anything else falls back to the fit.
        const si = get().stepInfo;
        const exact = si ? exactCylinderForSelection(tris, si.cadPatchIds, si.faces) : null;
        const fit = exact
          ? {
              ok: true as const,
              axis: transformDir(si!.toWorld, exact.axis),
              point: transformPoint(si!.toWorld, exact.origin),
              radius: exact.radius,
              residual: 0,
              exact: true,
            }
          : positions
            ? fitCylinderFromSelection(positions, tris)
            : null;
        if (fit?.ok) {
          cylPatch = { tris, cyl: fit, cylError: undefined };
        } else {
          const pct =
            fit && isFinite(fit.residual) ? ` (${(fit.residual * 100).toFixed(0)}% off-round)` : "";
          const what = target.kind === "bearing" ? "A bearing load" : "A cylindrical support";
          cylPatch = {
            tris: prevTris,
            cyl: null,
            cylError: `Selection isn’t a cylinder${pct} — ${what} needs a cylindrical surface.`,
          };
        }
      }
    }
    set({
      bcs: get().bcs.map((b) => {
        if (b.id !== id) return b;
        // A manual selection edit ends any "paused on hidden body" state.
        if (cylPatch) return { ...b, ...cylPatch, bodyOff: undefined, origTris: undefined };
        const next: Bc = { ...b, tris, bodyOff: undefined, origTris: undefined };
        // A direction-mode force that still auto-tracks re-aims along the new
        // selection's average normal (magnitude preserved).
        if (b.kind === "force" && b.forceMode === "direction" && b.forceDirAuto !== false) {
          const n = selectionNormal(positions, tris);
          if (n) {
            next.forceDir = n;
            next.force = resolveForce(next);
          }
        }
        // A point mass initializes its CG at the patch centroid on FIRST
        // selection (zero lever arm, predictable). Later re-selections leave the
        // user's CG alone — "reset to centroid" in the panel re-snaps it.
        if (b.kind === "mass" && prevTris.length === 0 && tris.length > 0) {
          const c = selectionCentroid(positions, tris);
          if (c) next.point = c;
        }
        return next;
      }),
    });
    // Once it owns surfaces it is no longer a throwaway (see dropUnassignedBc).
    // A rejected cylinder pick reverts to the previous (possibly empty)
    // selection, so read the stored result back rather than trusting `tris`.
    if (id === pristineBcId && (get().bcs.find((b) => b.id === id)?.tris.length ?? 0) > 0) {
      pristineBcId = null;
    }
    markResultsStale(set, get, "loads");
    pushBcGlyphs(get);
    void pushBcs(get);
  },

  resizeBcSelection(delta) {
    const st = get();
    const bc = st.bcs.find((b) => b.id === st.activeBcId);
    const positions = st.model?.positions;
    if (!bc || !positions || bc.tris.length === 0) return;
    const next =
      delta > 0 ? growSelection(positions, bc.tris) : shrinkSelection(positions, bc.tris);
    if (next.length !== bc.tris.length) st.updateBcTris(bc.id, next);
  },

  updateBcParams(id, params) {
    set({ bcs: get().bcs.map((b) => (b.id === id ? { ...b, ...params } : b)) });
    markResultsStale(set, get, "loads");
    pushBcGlyphs(get);
    void pushBcs(get);
  },

  toggleBcAxis(id, axis) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const axes: [boolean, boolean, boolean] = [...(bc.axes ?? [false, false, false])];
    axes[axis] = !axes[axis];
    get().updateBcParams(id, { axes });
  },

  toggleBcCylDof(id, dof) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const cylDof: [boolean, boolean, boolean] = [...(bc.cylDof ?? [true, false, true])];
    cylDof[dof] = !cylDof[dof];
    get().updateBcParams(id, { cylDof });
  },

  setForceMode(id, mode) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    if (mode === "components") {
      // Keep the resolved vector — the components editor picks it straight up.
      get().updateBcParams(id, { forceMode: "components", force: resolveForce(bc) });
      return;
    }
    // Direction mode: default the direction to the selection's average normal
    // while it still auto-tracks; magnitude carries over from the components.
    const auto = bc.forceDirAuto !== false;
    let dir: [number, number, number] = bc.forceDir ?? [0, 0, -1];
    if (auto) {
      const n = selectionNormal(get().model?.positions, bc.tris);
      if (n) dir = n;
    }
    const mag = forceMagFor(bc);
    const next: Bc = { ...bc, forceMode: "direction", forceDir: dir, forceMag: mag, forceDirAuto: auto };
    get().updateBcParams(id, {
      forceMode: "direction",
      forceDir: dir,
      forceMag: mag,
      forceDirAuto: auto,
      force: resolveForce(next),
    });
  },

  setForceMag(id, mag) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const next: Bc = { ...bc, forceMag: mag };
    get().updateBcParams(id, { forceMag: mag, force: resolveForce(next) });
  },

  setForceDir(id, dir) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const len = Math.hypot(dir[0], dir[1], dir[2]);
    if (len < 1e-12) return;
    const unit: [number, number, number] = [dir[0] / len, dir[1] / len, dir[2] / len];
    const mag = forceMagFor(bc);
    const next: Bc = { ...bc, forceDir: unit, forceMag: mag };
    get().updateBcParams(id, {
      forceDir: unit,
      forceMag: mag,
      forceDirAuto: false,
      force: resolveForce(next),
    });
  },

  flipForceDir(id) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    // Direction mode: reverse the unit direction. Components mode: negate the
    // whole vector (so the button works either way).
    if (bc.forceMode === "direction") {
      const d = bc.forceDir ?? [0, 0, -1];
      const flipped: [number, number, number] = [-d[0], -d[1], -d[2]];
      const next: Bc = { ...bc, forceDir: flipped };
      get().updateBcParams(id, { forceDir: flipped, forceDirAuto: false, force: resolveForce(next) });
    } else {
      const f = bc.force ?? [0, 0, 0];
      get().updateBcParams(id, { force: [-f[0], -f[1], -f[2]] });
    }
  },

  resetForceDirToNormal(id) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const n = selectionNormal(get().model?.positions, bc.tris);
    if (!n) return;
    const next: Bc = { ...bc, forceDir: n };
    get().updateBcParams(id, { forceDir: n, forceDirAuto: true, force: resolveForce(next) });
  },

  setMomentDir(id, dir) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const l = Math.hypot(dir[0], dir[1], dir[2]);
    if (l < 1e-12) return;
    const unit: [number, number, number] = [dir[0] / l, dir[1] / l, dir[2] / l];
    const mag = bc.momentMag ?? Math.hypot(...(bc.moment ?? [0, 0, 0])) ?? 0;
    get().updateBcParams(id, {
      momentMode: "direction",
      momentDir: unit,
      momentMag: mag,
      moment: [unit[0] * mag, unit[1] * mag, unit[2] * mag],
    });
  },

  flipMomentDir(id) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const m = bc.moment ?? [0, 0, 0];
    const d = bc.momentDir ?? [0, 0, 1];
    get().updateBcParams(id, {
      moment: [-m[0], -m[1], -m[2]],
      momentDir: [-d[0], -d[1], -d[2]],
    });
  },

  resetMomentDirToNormal(id) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const n = selectionNormal(get().model?.positions, bc.tris);
    if (!n) return;
    get().setMomentDir(id, n);
  },

  // ---- acceleration (kind "accel") — mirrors the force dual-mode helpers ----
  setAccelMode(id, mode) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    if (mode === "components") {
      get().updateBcParams(id, { accelMode: "components", accel: resolveAccel(bc) });
      return;
    }
    // Direction mode: keep the current vector's direction + magnitude.
    const cur = resolveAccel(bc);
    const mag = bc.accelMag ?? Math.hypot(cur[0], cur[1], cur[2]) ?? 0;
    const dir = bc.accelDir ?? (mag > 0 ? [cur[0] / mag, cur[1] / mag, cur[2] / mag] : [0, 0, -1]);
    const next: Bc = { ...bc, accelMode: "direction", accelDir: dir as [number, number, number], accelMag: mag };
    get().updateBcParams(id, { accelMode: "direction", accelDir: next.accelDir, accelMag: mag, accel: resolveAccel(next) });
  },

  setAccelMag(id, mag) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const next: Bc = { ...bc, accelMag: mag };
    get().updateBcParams(id, { accelMag: mag, accel: resolveAccel(next) });
  },

  setAccelDir(id, dir) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const len = Math.hypot(dir[0], dir[1], dir[2]);
    if (len < 1e-12) return;
    const unit: [number, number, number] = [dir[0] / len, dir[1] / len, dir[2] / len];
    const mag = bc.accelMag ?? Math.hypot(...(bc.accel ?? [0, 0, 0])) ?? 0;
    const next: Bc = { ...bc, accelMode: "direction", accelDir: unit, accelMag: mag };
    get().updateBcParams(id, { accelMode: "direction", accelDir: unit, accelMag: mag, accel: resolveAccel(next) });
  },

  flipAccelDir(id) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    if (bc.accelMode === "direction") {
      const d = bc.accelDir ?? [0, 0, -1];
      const flipped: [number, number, number] = [-d[0], -d[1], -d[2]];
      const next: Bc = { ...bc, accelDir: flipped };
      get().updateBcParams(id, { accelDir: flipped, accel: resolveAccel(next) });
    } else {
      const a = bc.accel ?? [0, 0, 0];
      get().updateBcParams(id, { accel: [-a[0], -a[1], -a[2]] });
    }
  },

  setAccelOneGDown(id) {
    get().updateBcParams(id, {
      accelMode: "direction",
      accelDir: [0, 0, -1],
      accelMag: ONE_G_MMS2,
      accel: [0, 0, -ONE_G_MMS2],
    });
  },

  // ---- point mass (kind "mass") ----
  setMassGrams(id, grams) {
    get().updateBcParams(id, { massGrams: Math.max(0, grams) });
  },

  setMassPoint(id, point) {
    get().updateBcParams(id, { point });
  },

  resetMassPointToCentroid(id) {
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    const c = selectionCentroid(get().model?.positions, bc.tris);
    if (!c) return;
    get().updateBcParams(id, { point: c });
  },

  applyPickedDir(normal) {
    const id = get().activeBcId;
    if (!id) return;
    const bc = get().bcs.find((b) => b.id === id);
    if (!bc) return;
    if (bc.kind === "moment") {
      // Multi-step: aim THIS step's moment axis; single-step edits the base BC.
      const step = get().loadSteps.length > 1 ? activeStep(get()) : undefined;
      if (step) {
        const cur = step.overrides[id]?.moment ?? bc.moment ?? [0, 0, 0];
        const mag = Math.hypot(cur[0], cur[1], cur[2]) || bc.momentMag || 100;
        get().setStepMoment(step.id, id, [normal[0] * mag, normal[1] * mag, normal[2] * mag]);
      } else {
        get().setMomentDir(id, normal);
      }
      return;
    }
    if (bc.kind !== "force" && bc.kind !== "bearing") return;
    // Multi-step: aim THIS step's force vector along the clicked face (keep its
    // magnitude); single-step edits the base BC's direction.
    const step = get().loadSteps.length > 1 ? activeStep(get()) : undefined;
    if (step) {
      const cur = step.overrides[id]?.force ?? bc.force ?? [0, 0, 0];
      const mag = Math.hypot(cur[0], cur[1], cur[2]) || forceMagFor(bc);
      get().setStepForce(step.id, id, [normal[0] * mag, normal[1] * mag, normal[2] * mag]);
      return;
    }
    if (bc.forceMode !== "direction") get().setForceMode(id, "direction");
    get().setForceDir(id, normal);
  },

  // ---- load steps (FEA load cases) — see DESIGN §13 ----
  // The active step's effective BCs drive the solve (pushBcs reads it), so
  // selecting a step or editing its overrides re-syncs the engine + the live
  // RBM check and stales any standing result. Edits to a non-active step only
  // mutate state. The batch "solve every step" pass + per-step result roster
  // land in the next milestone; here Solve runs whichever step is active.
  addLoadStep() {
    const steps = get().loadSteps;
    const step = makeLoadStep(`Load step ${steps.length + 1}`);
    // Seed the new step from the one you were on (values + on/off), so it starts
    // like its predecessor instead of resetting to base — tweak from there.
    const src = steps.find((s) => s.id === get().activeLoadStepId) ?? steps[steps.length - 1];
    if (src) {
      step.overrides = cloneOverrides(src.overrides);
      step.includeInOptimize = src.includeInOptimize;
      step.weight = src.weight;
    }
    set({ loadSteps: [...steps, step], activeLoadStepId: step.id });
    void pushBcs(get);
    pushBcGlyphs(get);
  },

  removeLoadStep(id) {
    const steps = get().loadSteps;
    if (steps.length <= 1) return; // always keep at least one step
    const next = steps.filter((s) => s.id !== id);
    const switched = get().activeLoadStepId === id;
    const active = switched ? next[0].id : get().activeLoadStepId;
    set({ loadSteps: next, activeLoadStepId: active });
    if (switched) {
      markResultsStale(set, get, "loads");
      void pushBcs(get);
      pushBcGlyphs(get);
    }
  },

  renameLoadStep(id, name) {
    set({ loadSteps: get().loadSteps.map((s) => (s.id === id ? { ...s, name } : s)) });
  },

  setActiveLoadStep(id) {
    if (!get().loadSteps.some((s) => s.id === id) || id === get().activeLoadStepId) return;
    set({ activeLoadStepId: id });
    markResultsStale(set, get, "loads");
    void pushBcs(get);
    pushBcGlyphs(get);
  },

  setStepBcActive(stepId, bcId, active) {
    set({ loadSteps: patchStepOverride(get().loadSteps, stepId, bcId, { active }) });
    syncIfActiveStep(set, get, stepId);
  },

  setStepForce(stepId, bcId, force) {
    set({ loadSteps: patchStepOverride(get().loadSteps, stepId, bcId, { force }) });
    syncIfActiveStep(set, get, stepId);
  },

  aimStepForceAlongNormal(stepId, bcId) {
    const bc = get().bcs.find((b) => b.id === bcId);
    if (!bc) return;
    const n = selectionNormal(get().model?.positions, bc.tris);
    if (!n) return;
    const cur = get().loadSteps.find((s) => s.id === stepId)?.overrides[bcId]?.force ?? bc.force ?? [0, 0, 0];
    const mag = Math.hypot(cur[0], cur[1], cur[2]) || forceMagFor(bc);
    get().setStepForce(stepId, bcId, [n[0] * mag, n[1] * mag, n[2] * mag]);
  },

  setStepPressure(stepId, bcId, pressure) {
    set({ loadSteps: patchStepOverride(get().loadSteps, stepId, bcId, { pressure }) });
    syncIfActiveStep(set, get, stepId);
  },

  setStepMoment(stepId, bcId, moment) {
    set({ loadSteps: patchStepOverride(get().loadSteps, stepId, bcId, { moment }) });
    syncIfActiveStep(set, get, stepId);
  },

  aimStepMomentAlongNormal(stepId, bcId) {
    const bc = get().bcs.find((b) => b.id === bcId);
    if (!bc) return;
    const n = selectionNormal(get().model?.positions, bc.tris);
    if (!n) return;
    const cur =
      get().loadSteps.find((s) => s.id === stepId)?.overrides[bcId]?.moment ?? bc.moment ?? [0, 0, 0];
    const mag = Math.hypot(cur[0], cur[1], cur[2]) || bc.momentMag || 100;
    get().setStepMoment(stepId, bcId, [n[0] * mag, n[1] * mag, n[2] * mag]);
  },

  setStepAccel(stepId, bcId, accel) {
    set({ loadSteps: patchStepOverride(get().loadSteps, stepId, bcId, { accel }) });
    syncIfActiveStep(set, get, stepId);
  },

  setStepIncludeOptimize(stepId, include) {
    set({
      loadSteps: get().loadSteps.map((s) => (s.id === stepId ? { ...s, includeInOptimize: include } : s)),
    });
  },

  setStepWeight(stepId, weight) {
    set({ loadSteps: get().loadSteps.map((s) => (s.id === stepId ? { ...s, weight } : s)) });
  },

  setMaterial(m) {
    m = normalizeMaterial(m);
    set({ material: m });
    // Isotropic material ⇒ no print stack: the analyze toggle and the
    // graded/binary optimizer modes are structurally gone, not just hidden.
    // (FDM→FDM keeps whatever the user had; FDM can still run Part Topo.)
    if (isIsotropic(m)) {
      if (get().analyzeMode !== "solid") set({ analyzeMode: "solid" });
      if (get().optMode !== "solid") get().setOptMode("solid");
      if (get().appMode === "buildsim") get().setAppMode("optimize");
      if (get().sfMeasure !== "material") set({ sfMeasure: "material" });
      // The worst-case / layer SF views don't exist for isotropic — land the
      // field picker on the pure material criterion instead.
      const rf = get().resultField;
      if (rf === "sf" || rf === "sfz") set({ resultField: "sfm" });
      else if (rf === "sfx" || rf === "sfzx") set({ resultField: "sfmx" });
    }
    markResultsStale(set, get, "material");
    void engine.setMaterial(m.e0, m.nu, m.density, m.strength, m.strengthZ, m.shearStrengthZ);
    void engine.setSnapWall(
      get().snapVoxel && !isIsotropic(m) ? get().perimeters * get().lineWidth : 0
    );
  },

  updateMaterial(index, m) {
    m = normalizeMaterial(m);
    const mats = get().materials.slice();
    const wasSelected = mats[index]?.name === get().material.name;
    mats[index] = m;
    set({ materials: mats });
    saveSettings(mats, get().curves, get().levelSettings);
    if (wasSelected) {
      get().setMaterial(m);
    }
  },

  addMaterial(process) {
    const custom: Material =
      process === "isotropic"
        ? isotropicMaterial({ name: "Custom (isotropic)", e0: 70000, nu: 0.33, density: 2.7, yieldStrength: 100, ultimateStrength: 120, tangentModulus: 700, strainAtRupture: 0.1, cte: 23e-6 })
        : { name: "Custom", e0: 2000, nu: 0.35, density: 1.2, strength: 40, strengthZ: 28, shrink: 0.005, shrinkZ: 0.0025, yieldStrength: 36 };
    const mats = [...get().materials, custom];
    set({ materials: mats });
    saveSettings(mats, get().curves, get().levelSettings);
  },

  removeMaterial(index) {
    const mats = get().materials.filter((_, i) => i !== index);
    if (!mats.length) return;
    const removedSelected = get().materials[index]?.name === get().material.name;
    set({ materials: mats });
    saveSettings(mats, get().curves, get().levelSettings);
    if (removedSelected) get().setMaterial(mats[0]);
  },

  resetMaterials() {
    const mats = DEFAULT_MATERIALS.map((m) => ({ ...m }));
    set({ materials: mats });
    saveSettings(mats, get().curves, get().levelSettings);
    const sel = mats.find((m) => m.name === get().material.name) ?? mats[0];
    get().setMaterial(sel);
  },

  duplicateMaterial(index) {
    const src = get().materials[index];
    if (!src) return;
    const mats = [...get().materials, { ...src, name: `${src.name} (copy)` }];
    set({ materials: mats });
    saveSettings(mats, get().curves, get().levelSettings);
  },

  openMaterialsManager(open) {
    set({ materialsManagerOpen: open });
  },

  openPropsManager(open) {
    set({ propsManagerOpen: open });
  },

  setActivePropertySet(id) {
    const st = get();
    if (id === st.activeSetId) return;
    const s = st.propertySets.find((x) => x.id === id);
    if (!s) return;
    const curves = mirrorCurves(s);
    // Same class of change as the anisotropic toggle: the infill material
    // model moved under every existing result.
    set({ activeSetId: id, curves, printedStats: null });
    savePropsLibrary(st.propertySets, id);
    saveSettings(st.materials, curves, st.levelSettings);
    markResultsStale(set, get, "print", "opt");
  },

  duplicatePropertySet(id) {
    const st = get();
    const src = st.propertySets.find((x) => x.id === id);
    if (!src) return;
    const dup: InfillPropertySet = {
      ...src,
      id: crypto.randomUUID(),
      version: 1,
      name: uniqueSetName(`${src.name} (copy)`, st.propertySets),
      curve: { ...src.curve },
      ratios: { ...src.ratios },
      calibratedBand: [...src.calibratedBand],
      provenance: { ...src.provenance },
      // The copy is the user's — editable, embeddable, theirs to license.
      embedInProject: true,
      origin: "user",
    };
    const sets = [...st.propertySets, dup];
    set({ propertySets: sets });
    savePropsLibrary(sets, st.activeSetId);
  },

  updatePropertySet(id, patch) {
    const st = get();
    const i = st.propertySets.findIndex((x) => x.id === id);
    if (i < 0 || st.propertySets[i].origin !== "user") return;
    const merged: InfillPropertySet = {
      ...st.propertySets[i],
      ...patch,
      curve: { ...(patch.curve ?? st.propertySets[i].curve) },
      ratios: { ...(patch.ratios ?? st.propertySets[i].ratios) },
    };
    if (!isPhysicalRatios(merged.ratios)) {
      set({
        notice:
          "Those ratios are not a physically valid material (the stiffness tensor loses positive definiteness) — change rejected.",
      });
      return;
    }
    const sets = st.propertySets.slice();
    sets[i] = merged;
    const isActive = st.activeSetId === id;
    const physicsChanged = "curve" in patch || "ratios" in patch;
    const curves = isActive ? mirrorCurves(merged) : st.curves;
    set({
      propertySets: sets,
      curves,
      ...(isActive && physicsChanged ? { printedStats: null } : {}),
    });
    savePropsLibrary(sets, st.activeSetId);
    if (isActive) saveSettings(st.materials, curves, st.levelSettings);
    if (isActive && physicsChanged) markResultsStale(set, get, "print", "opt");
  },

  deletePropertySet(id) {
    const st = get();
    const s = st.propertySets.find((x) => x.id === id);
    if (!s || s.origin === "builtin" || st.activeSetId === id) return;
    const sets = st.propertySets.filter((x) => x.id !== id);
    set({ propertySets: sets });
    savePropsLibrary(sets, st.activeSetId);
  },

  importPropertySets(text) {
    const st = get();
    const { sets: incoming, errors } = parseFilaprops(text);
    const { library, report } = mergeImport(st.propertySets, incoming);
    set({ propertySets: library });
    savePropsLibrary(library, st.activeSetId);
    // The ACTIVE set may have been replaced by a newer version — the physics
    // under existing results moved, same as switching sets.
    const act = st.activeSetId ? library.find((x) => x.id === st.activeSetId) : null;
    if (act && report.replaced.includes(act.name)) {
      const curves = mirrorCurves(act);
      set({ curves, printedStats: null });
      saveSettings(st.materials, curves, st.levelSettings);
      markResultsStale(set, get, "print", "opt");
    }
    return describeMerge(report, errors);
  },

  openSettings(open) {
    set({ settingsOpen: open });
  },

  openLoadSteps(open) {
    set({ loadStepsOpen: open });
  },

  openImprint(open) {
    set({ imprintOpen: open });
  },

  maybeShowSupport() {
    if (!supportSuppressed()) set({ supportOpen: true });
  },

  closeSupport(dontShowAgain) {
    set({ supportOpen: false });
    if (dontShowAgain) {
      try {
        localStorage.setItem(SUPPORT_SUPPRESS_KEY, String(Date.now() + SUPPORT_SUPPRESS_MS));
      } catch {
        // storage blocked: the decision just won't persist
      }
    }
  },

  setResolution(r) {
    set({ resolution: r });
    if (r === "custom" && get().customH <= 0) {
      // Seed the cell size from the current grid (or the Normal preset).
      const s = get();
      const h =
        s.voxelInfo?.h ??
        (bboxVolume(s) > 0 ? Math.cbrt(bboxVolume(s) / RESOLUTIONS.normal) : 1);
      set({ customH: Math.round(h * 100) / 100 });
    }
    invalidateResults(set, get);
    invalidateGrid(set, get);
    void pushResolution(get);
  },

  setCustomH(v) {
    set({ customH: Math.min(20, Math.max(0.05, v)) });
    if (get().resolution === "custom") {
      invalidateResults(set, get);
      invalidateGrid(set, get);
      void pushResolution(get);
    }
  },

  setBudget(v) {
    // Infill budget: mean interior density, bounded by the printable band
    // of the active mode (graded: floor..cap; binary: binary floor..90).
    const [lo, hi] = budgetBounds(get());
    set({ budget: Math.min(hi, Math.max(lo, Math.round(v))) });
    markResultsStale(set, get, "opt");
  },
  setPattern(p) {
    // The pattern law feeds the next solve/optimize; both the as-printed and
    // the optimized results were built with the old curve.
    set({ pattern: p, printedStats: null });
    markResultsStale(set, get, "print", "opt");
  },
  setPerimeters(v) {
    set({ perimeters: Math.min(8, Math.max(1, Math.round(v))), printedStats: null });
    if (get().snapVoxel) {
      // The wall changed: with snapping on the engine rebuilds the grid.
      invalidateResults(set, get);
      invalidateGrid(set, get);
    } else {
      // No snap: the grid survives, but the skin band differs — the as-printed
      // and optimized results no longer match the wall.
      markResultsStale(set, get, "print", "opt");
    }
    void pushSnap(get);
  },
  setLineWidth(v) {
    set({ lineWidth: Math.min(1.5, Math.max(0.1, v)), printedStats: null });
    if (get().snapVoxel) {
      invalidateResults(set, get);
      invalidateGrid(set, get);
    } else {
      markResultsStale(set, get, "print", "opt");
    }
    void pushSnap(get);
  },
  setTopBottomLayers(v) {
    set({ topBottomLayers: Math.min(20, Math.max(0, Math.round(v))), printedStats: null });
    markResultsStale(set, get, "print", "opt");
    if (get().viewMode === "mesh") void refreshMeshView(set, get);
  },
  setLayerHeight(v) {
    set({ layerHeight: Math.min(0.6, Math.max(0.04, v)), printedStats: null });
    markResultsStale(set, get, "print", "opt");
    if (get().viewMode === "mesh") void refreshMeshView(set, get);
  },
  setPrintInfill(v) {
    const pct = Math.min(100, Math.max(5, Math.round(v)));
    set({ printInfill: pct, printedStats: null });
    // Print infill is an AS-PRINTED knob — stale only that baseline.
    markResultsStale(set, get, "print");
    // "Here's your print today — now beat it": the optimizer's budget follows
    // the print setting (clamped to its band). Update it inline, NOT via
    // setBudget, so the budget-follow doesn't also stale the optimized result.
    const [blo, bhi] = budgetBounds(get());
    set({ budget: Math.min(bhi, Math.max(blo, pct)) });
    // The mesh view's element-density colors follow the infill setting —
    // debounce the rebuild while the slider drags.
    if (get().viewMode === "mesh") {
      if (meshCutTimer) clearTimeout(meshCutTimer);
      meshCutTimer = setTimeout(() => {
        void refreshMeshView(set, get);
      }, 200);
    }
  },
  setSnapVoxel(on) {
    set({ snapVoxel: on });
    // The engine drops grid + results when the snap value actually changes.
    invalidateResults(set, get);
    invalidateGrid(set, get);
    void pushSnap(get);
  },
  setAnisotropicInfill(on) {
    // Changes the material model, so any as-printed result is stale.
    set({ anisotropicInfill: on, printedStats: null });
  },

  setCompositeSkin(on) {
    set({ compositeSkin: on, printedStats: null });
    // The grid survives (classification is per-solve); results and the
    // mesh-view skin tint don't.
    invalidateResults(set, get);
    invalidateGrid(set, get);
    if (get().model) void engine.setCompositeSkin(on);
  },
  setAppMode(m) {
    if (m === get().appMode) return;
    // Build Sim is an FDM workspace — an isotropic part has no build to simulate.
    if (m === "buildsim" && isIsotropic(get().material)) return;
    // Results are workspace-specific: clear the live result + deformed view so
    // Build Sim's warp can't show (or mark Analyze "done") in the other workspace.
    clearLiveResultView(set, get);
    // Build Sim has a 4-station rail; clamp the carriage when switching in.
    const maxStep = m === "buildsim" ? 4 : 6;
    // The inherent-strain mesh view is Build-Sim only.
    if (m !== "buildsim" && get().strainView) {
      set({ strainView: false });
      sceneEvents.onMeshFieldColor?.(false);
    }
    set({ appMode: m, activeStep: Math.min(get().activeStep, maxStep) });
  },
  async setBuildState(s) {
    const prev = get().buildState;
    set({ buildState: s });
    // Before a run (or in the other workspace) the toggle just picks which state
    // the NEXT run shows. When a build result is on screen, flip it live: both
    // states are cached in the engine, so this is a re-map, not a re-solve.
    if (prev === s || get().busy || get().appMode !== "buildsim" || !get().buildResult) return;
    try {
      const out = await engine.setBuildState(s);
      const maxDisp = out.stats.maxDisplacement;
      // Hold the CURRENTLY SHOWN geometric exaggeration across the flip (the
      // two states have different max |u|, so the scene re-anchors autoScale =
      // 0.08·diag/maxDisp below): shown = autoScale·deformScale, so set
      // deformScale = shown/autoScale(new). This also preserves a factor the
      // user typed into the legend.
      const shown = get().autoScale * get().deformScale;
      const bb = get().model?.bbox;
      let deformScale = get().deformScale;
      if (bb && Number.isFinite(shown)) {
        const diag = Math.hypot(bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]);
        const autoS = (0.08 * diag) / Math.max(maxDisp, 1e-9);
        deformScale = shown / autoS;
      }
      const cur = get().stats;
      set({
        stats: cur ? { ...cur, maxDisplacement: maxDisp } : cur,
        deformScale,
      });
      sceneEvents.onDisplacements?.(out.displacements, {
        // This state's OWN anchor — the roster reference would silently change
        // the shown factor between on-bed and released.
        maxDisplacement: maxDisp,
      });
      sceneEvents.onViewState?.("deformed", deformScale);
      // Stress fields are state-dependent (residual stress differs on bed vs
      // released) and cached per solution — drop the cache and repaint the
      // active field for the new state. (|u| repaints from the new disp buffer.)
      session.clearFields();
      await pushScalarField(set, get);
      appendLog(
        set,
        `Build state → ${s === "released" ? "released (off bed)" : "on bed"} · max |u| ${maxDisp.toExponential(2)} mm ×${Number.isFinite(shown) ? +shown.toFixed(1) : 1}`
      );
    } catch {
      // The cached states no longer match the current grid — force a re-run.
      set({ buildResult: null });
    }
  },
  setBuildBedTemp(v) {
    set({ buildBedTemp: Math.min(200, Math.max(0, v)) });
  },
  setBuildChamberTemp(v) {
    set({ buildChamberTemp: Math.min(150, Math.max(0, v)) });
  },
  setAnalyzeMode(m) {
    // Isotropic material: there is no print stack, "solid" is the only physics.
    if (isIsotropic(get().material) && m !== "solid") return;
    set({ analyzeMode: m });
  },
  setAnalysisType(t) {
    set({ analysisType: t });
  },
  setModalModeCount(n) {
    set({ modalModeCount: Math.max(1, Math.min(20, Math.round(n))) });
  },
  setFreeFree(on) {
    set({ freeFree: on });
  },

  setMeshDensity(on) {
    set({ meshDensity: on });
    sceneEvents.onMeshDensity?.(on);
  },

  async setStrainView(on) {
    // Turning it on resets the scrubber to "all layers" (0 → resolved to nz).
    set({ strainView: on, strainLayer: on ? 0 : get().strainLayer });
    if (!on) sceneEvents.onMeshFieldColor?.(false);
    if (get().viewMode === "mesh") await refreshMeshView(set, get);
  },

  async setStrainLayer(layer) {
    set({ strainLayer: Math.max(1, Math.round(layer)) });
    if (get().viewMode === "mesh" && get().strainView) await refreshMeshView(set, get);
  },

  toggleBandedContour() {
    const on = !get().bandedContour;
    set({ bandedContour: on });
    sceneEvents.onBandedContour?.(on, get().bandCount);
  },

  setBandCount(n) {
    // Adjusting the band count (scrolling the legend) implies banded display.
    const count = Math.max(CONTOUR_BANDS_MIN, Math.min(CONTOUR_BANDS_MAX, Math.round(n)));
    if (count === get().bandCount && get().bandedContour) return;
    set({ bandCount: count, bandedContour: true });
    sceneEvents.onBandedContour?.(true, count);
  },

  setSmoothStress(on) {
    set({ smoothStress: on });
    if (!get().model) return;
    void (async () => {
      await engine.setSmoothStress(on);
      // Pure post-processing: the solution stays valid — just re-fetch the
      // active field and the dock's min-SF under the new sampling.
      session.clearAllFields();
      clearEnvelopeCache(); // reduced fields were sampled at the old setting
      if (get().hasResult) {
        await pushScalarField(set, get);
        await refreshMinSf(set, get);
      }
    })();
  },

  setLayerShear(on) {
    set({ layerShear: on });
    if (!get().model) return;
    void (async () => {
      await engine.setLayerShear(on);
      // Display-side derived: sfz/sf re-derive under the toggled criterion;
      // the sweep/preview were computed with the other one — deleted via
      // clearEnvelopeCache → clearOrientationSweep.
      session.clearAllFields();
      clearEnvelopeCache();
      if (get().hasResult) {
        await pushScalarField(set, get);
        await refreshMinSf(set, get);
      }
    })();
  },

  onSectionPlaneMoved(normal, constant) {
    lastSectionPlane = { normal, constant };
    if (get().viewMode !== "mesh" || !get().sectionOn) return;
    if (meshCutTimer) clearTimeout(meshCutTimer);
    meshCutTimer = setTimeout(() => {
      void refreshMeshView(set, get);
    }, 140);
  },
  setSmoothIters(v) {
    const iters = Math.min(40, Math.max(0, Math.round(v)));
    set({ smoothIters: iters });
    // Live re-smooth of an existing result (also affects later exports).
    if (!get().optSummary) return;
    if (smoothTimer) clearTimeout(smoothTimer);
    smoothTimer = setTimeout(() => {
      void (async () => {
        try {
          const { regions } = await engine.resmoothRegions(iters);
          if (get().smoothIters !== iters || !get().optSummary) return;
          sceneEvents.onRegions?.(regions);
          sceneEvents.onRegionVisibility?.(get().regionVisible);
        } catch {
          // result vanished mid-drag: ignore
        }
      })();
    }, 160);
  },
  setNBins(v) {
    set({ nBins: v });
    // A pinned manual list is tied to the level count: re-spread it evenly
    // between its current lowest and highest level (strictly increasing —
    // rounding collisions are bumped apart).
    const ls = get().levelSettings;
    if (ls.mode === "manual" && ls.manual.length !== v) {
      const lo = ls.manual[0];
      const hi = ls.manual[ls.manual.length - 1];
      const manual = Array.from({ length: v }, (_, i) =>
        Math.round(lo + ((hi - lo) * i) / (v - 1))
      );
      for (let i = 1; i < manual.length; i++) {
        manual[i] = Math.max(manual[i], manual[i - 1] + 1);
      }
      for (let i = manual.length - 1; i > 0; i--) {
        manual[i] = Math.min(manual[i], 100 - (manual.length - 1 - i));
        manual[i - 1] = Math.min(manual[i - 1], manual[i] - 1);
      }
      get().updateLevelSettings({ manual });
    }
    markResultsStale(set, get, "opt");
  },
  setMinMemberMm(v) {
    // null = auto (4× line width); otherwise clamp to a sane printable range.
    set({ minMemberMm: v == null ? null : Math.min(10, Math.max(0, v)) });
    markResultsStale(set, get, "opt");
  },

  setGoal(g) {
    set({ goal: g });
    get().setBudget(get().budget); // re-clamp to the goal's band
  },

  setSfTarget(v) {
    // Keep inside the meaningful band: the SF display caps at 10, so a target
    // at/above the cap would be infeasible by construction (§17).
    set({ sfTarget: Math.min(9.5, Math.max(1, v)) });
    markResultsStale(set, get, "opt");
  },
  setSfMeasure(m) {
    // Isotropic material: layer adhesion does not exist as a failure mode.
    if (isIsotropic(get().material) && m !== "material") return;
    set({ sfMeasure: m });
    markResultsStale(set, get, "opt");
  },

  setOptMode(m) {
    // Isotropic material: graded/binary are infill modes — Part Topo only.
    if (isIsotropic(get().material) && m !== "solid") return;
    set({ optMode: m });
    // Solid topology has no "match uniform stiffness" goal — force budget goal.
    if (m === "solid" && get().goal === "match") set({ goal: "budget" });
    get().setBudget(get().budget); // re-clamp to the mode's band
  },

  setRetainBc(on) {
    set({ retainBc: on });
    markResultsStale(set, get, "opt");
  },
  setSelfSupport(on) {
    set({ selfSupport: on });
    markResultsStale(set, get, "opt");
  },
  setOverhangDeg(deg) {
    // 0° = horizontal (no constraint) … 90° = vertical only.
    set({ overhangDeg: Math.min(90, Math.max(0, Math.round(deg))) });
    markResultsStale(set, get, "opt");
  },

  setSolidPattern(p) {
    set({ solidPattern: p });
    markResultsStale(set, get, "opt");
  },

  updateLevelSettings(p) {
    const levels = { ...get().levelSettings, ...p };
    if (levels.capPct < levels.floorPct + 10) levels.capPct = levels.floorPct + 10;
    set({ levelSettings: levels });
    saveSettings(get().materials, get().curves, levels);
    get().setBudget(get().budget); // floor/cap moved: re-clamp
  },

  setRegionVisible(index, on) {
    const vis = get().regionVisible.slice();
    vis[index] = on;
    set({ regionVisible: vis });
    sceneEvents.onRegionVisibility?.(vis);
  },

  setDensityThreshold(v) {
    set({ densityThreshold: v });
    if (isoTimer) clearTimeout(isoTimer);
    isoTimer = setTimeout(() => {
      void (async () => {
        const o = get().optSummary;
        if (!o) return;
        // Part Topo / binary: this ONE slider IS the export isosurface density —
        // it both previews (cutaway) and re-extracts the exported geometry.
        // Graded has no single export level, so it's a display-only cutaway.
        const drivesExport = o.solid || o.binary;
        if (v < 10 && !drivesExport) {
          // Below the printable floor everything is "inside" — cutaway off.
          sceneEvents.onOptShape?.(null, null);
          return;
        }
        try {
          const { positions, indices, density } = await engine.densityShape(v / 100);
          if (get().densityThreshold === v) sceneEvents.onOptShape?.(positions, indices, density);
          if (drivesExport) {
            const { regions } = await engine.setIsoThreshold(v / 100, get().smoothIters);
            if (get().densityThreshold !== v || !get().optSummary) return;
            set({
              regionInfos: regions.map((r) => ({ density: r.density })),
              regionVisible: regions.map(() => true),
            });
            sceneEvents.onRegions?.(regions);
            sceneEvents.onRegionVisibility?.(get().regionVisible);
            // Part Topo: the masked RESULT hull is cut at this same level —
            // refetch it (and the field painted on it) if the body is the
            // active result. Off-screen it just invalidates; the lazy load
            // on entering the results view picks up the new level.
            if (resultIsSolidBody(get())) {
              session.invalidateVoxelResult();
              if (get().viewMode === "deformed" && get().resultSurface === "voxel") {
                await session.loadVoxelResult();
                await pushScalarField(set, get);
              }
            }
          }
        } catch {
          // grid/result vanished mid-drag: ignore
        }
      })();
    }, 140);
  },

  setLogOpen(open) {
    set({ logOpen: open });
  },

  clearLog() {
    set({ logLines: [] });
  },

  logNote(msg) {
    appendLog(set, msg);
  },

  // ---- DESIGN §27: local refinement ----------------------------------------

  offerRefine(point, screen) {
    if (!refinableResult(get())) return;
    set({ refineOffer: { at: point, screen } });
  },

  dismissRefineOffer() {
    if (get().refineOffer) set({ refineOffer: null });
  },

  async beginRefine(point, screen) {
    const s = get();
    if (!refinableResult(s)) return;
    // §27 dec. 15, amended: the box lives on the UNDEFORMED geometry (that is
    // where the analysis grid is), so an exaggerated part would show it floating
    // off the surface that was clicked. Drop the exaggeration for the duration
    // and put it back on close — the same handshake the reaction view uses.
    if (s.refinePrevDeform === null && s.deformScale !== 0) {
      set({ refinePrevDeform: s.deformScale });
      s.setDeformScale(0);
    }
    set({
      refineOffer: null,
      refine: {
        at: point,
        screen,
        // Keep the card wherever it was last dragged to this session: reopening
        // it at the dock every time undoes the user's arrangement.
        card: s.refine?.card ?? null,
        halfCells: REFINE_HALF_CELLS,
        tier: 4,
        // The voxel re-solve stays the default everywhere, including on a STEP
        // import: it is the validated shipping path, and the surface modes are
        // a different read-back convention rather than a strictly better one.
        // Sticky within a session once the user picks another.
        mode: (surfaceRefinable(s) && s.refine?.mode) || "voxel",
        // Cells, not the part surface: the refined sub-grid's own hull is the
        // mesh the reported number was read off, and it shows the refinement
        // plainly — the part surface has to be clipped to the box and carries
        // the same staircase the refinement exists to see past. Sticky within
        // a session once the user picks the other one.
        surface: s.refine?.surface ?? "voxel",
        plan: null,
        result: null,
        range: null,
        resultId: s.activeResultId,
        field: s.resultField,
        busy: false,
        stage: null,
        error: null,
      },
    });
    sceneEvents.onRefineHull?.(null);
    restoreRefineLegend(set, get);
    await priceRefineBox(set, get);
  },

  async setRefineBox(halfCells) {
    const r = get().refine;
    if (!r || r.busy) return;
    const n = Math.round(Math.min(REFINE_HALF_MAX, Math.max(REFINE_HALF_MIN, halfCells)));
    if (n === r.halfCells) return;
    // Changing the box invalidates the reading it produced, never silently
    // leaving old numbers next to a new outline.
    set({ refine: { ...r, halfCells: n, result: null, range: null, error: null } });
    sceneEvents.onRefineHull?.(null);
    restoreRefineLegend(set, get);
    await priceRefineBox(set, get);
  },

  async setRefineTier(tier) {
    const r = get().refine;
    if (!r || r.busy || r.tier === tier) return;
    set({ refine: { ...r, tier, result: null, range: null, error: null } });
    sceneEvents.onRefineHull?.(null);
    restoreRefineLegend(set, get);
    await priceRefineBox(set, get);
  },

  async setRefineMode(mode) {
    const s = get();
    const r = s.refine;
    if (!r || r.busy || r.mode === mode) return;
    if (mode !== "voxel" && !surfaceRefinable(s)) return;
    // A surface reading has no voxel hull to draw on, so the "Draw on" choice
    // collapses to the part surface. Leaving it on Cells would paint the CELL
    // field beside a surface number — two conventions, one legend, which is the
    // exact confusion §27 dec. 15 exists to prevent.
    const surface: RefineSurface = mode === "voxel" ? r.surface : "stl";
    set({ refine: { ...r, mode, surface, result: null, range: null, error: null } });
    sceneEvents.onRefineHull?.(null);
    restoreRefineLegend(set, get);
    await priceRefineBox(set, get);
  },

  async setRefineSurface(surface) {
    const r = get().refine;
    if (!r || r.busy || r.surface === surface) return;
    set({ refine: { ...r, surface } });
    if (!r.result) return; // nothing drawn yet
    try {
      const ov = await fetchRefineOverlay(r.field, surface);
      sceneEvents.onRefineHull?.(ov.data);
      const now = get().refine;
      if (now) {
        const range = widenToReported(ov.range, now.result, now.field);
        set({ refine: { ...now, surface: ov.surface, range } });
        pinRefineLegend(set, get, range, now.field);
      }
    } catch {
      sceneEvents.onRefineHull?.(null);
      restoreRefineLegend(set, get);
    }
  },

  setRefineCardPos(pos) {
    const r = get().refine;
    if (r) set({ refine: { ...r, card: pos } });
  },

  async runRefine() {
    const s = get();
    const r = s.refine;
    if (!r || r.busy || (r.plan?.overCap && r.mode !== "surface")) return;
    const printed = refinePrintedOpts(s);
    set({ refine: { ...r, busy: true, error: null } });
    appendLog(
      set,
      `Local refinement at (${r.at.map((v) => v.toFixed(2)).join(", ")}) — ` +
        (r.mode === "surface"
          ? `surface reading on the CAD triangles in a ±${r.halfCells}-cell box (no solve)`
          : `box ±${r.halfCells} cells at h/${r.tier}, ~${(r.plan?.cells ?? 0).toLocaleString()} cells` +
            (printed ? " — walls resolved + material inherited (2 solves)" : " — solid (1 solve)") +
            (r.mode === "both" ? ", then read on the CAD triangles" : ""))
    );
    try {
      // §28: a Solid voxel probe reads the CAD surface, so on a STEP import the
      // faces in the box are re-tessellated to the box cell first.
      const deepRun = printed === null && r.mode === "voxel";
      const facets = deepRun ? await prepareRefineSurface(set, get, r) : null;
      const mid = get().refine;
      if (!mid || mid.at !== r.at) return;
      set({ refine: { ...mid, stage: deepRun ? "Solving the box…" : null } });
      const out = await engine.localRefine(
        r.at,
        r.halfCells,
        r.tier,
        REFINE_CELL_CAP,
        r.field,
        r.mode,
        printed
      );
      if (out.deep && facets) out.deep.facets = facets;
      // The user may have moved on while it solved.
      const now = get().refine;
      if (!now || now.at !== r.at) return;
      // §28 dec. 3: a deep reading lives on the part SURFACE (A1eq corner
      // values); the sub-grid hull carries the cell field, a different number.
      const surface: RefineSurface = out.deep ? "stl" : r.surface;
      const ov = await fetchRefineOverlay(r.field, surface);
      sceneEvents.onRefineHull?.(ov.data);
      // The overlay is clipped to the DEEPEST box. When the gate nested, that
      // is a quarter-width box inside the one outlined, so outline it too —
      // otherwise the picture looks like a fraction of the box was simulated.
      const lv = out.deep?.levels;
      if (lv && lv.length === 2) {
        sceneEvents.onRefineBox?.(lv[0].lo, lv[0].hi, { lo: lv[1].lo, hi: lv[1].hi });
      }
      const range = widenToReported(ov.range, out, r.field);
      set({
        refine: {
          ...now,
          busy: false,
          stage: null,
          result: out,
          surface: ov.surface,
          range,
        },
      });
      pinRefineLegend(set, get, range, r.field);
      if (out.deep) {
        const d = out.deep;
        const last = d.levels[d.levels.length - 1];
        const rho = last.rhoCells === null || last.rhoCells >= 1e4 ? "flat" : `${last.rhoCells.toFixed(1)} cells/radius`;
        const fc = d.facets;
        appendLog(
          set,
          `  deep probe (A1eq): ${d.levels.length === 2 ? "gate fired, nested box h " + last.h.toFixed(4) : "one box"}, ${rho}` +
            (d.resolved ? "" : " — UNDER-RESOLVED, quote the interval") +
            (d.nestError ? `; nested box refused: ${d.nestError}` : "") +
            `; surface ${d.surface}` +
            (fc && "skipped" in fc ? ` (${fc.skipped})` : fc && fc.faces > 0 ? ` (${fc.faces} faces, ${fc.triangles.toLocaleString()} tris, ${(fc.ms / 1000).toFixed(1)} s)` : "")
        );
      }
      const f = refineHeadline(out, r.field);
      const solveLine = out.solve && out.diag
        ? `${out.solve.iterations} iterations, driver slip ${(100 * out.diag.driverSlip).toFixed(3)} %, ` +
          `cut faces ${(100 * out.diag.faceStress).toFixed(1)} %` +
          (out.diag.faceOk ? "" : " — BOX TOO SMALL")
        : "no solve";
      const shellLine = out.shell
        ? `; surface ${out.shell.trisScored.toLocaleString()}/${out.shell.trisTotal.toLocaleString()} elements` +
          `, edge/h ${out.shell.edgeHMean.toFixed(2)}` +
          (out.shell.skippedSliver > 0 ? `, ${out.shell.skippedSliver} slivers dropped` : "")
        : "";
      appendLog(
        set,
        `  ${solveLine}${shellLine}` +
          (f
            ? `; ${refineHeadlineKind(r.field)} ${f.value.toPrecision(4)} vs ` +
              `${f.fromShell ? "cells" : "global"} ${f.global.toPrecision(4)} ` +
              `(${f.deltaPct >= 0 ? "+" : ""}${f.deltaPct.toFixed(1)} %)`
            : "")
      );
    } catch (err) {
      const now = get().refine;
      const msg = err instanceof Error ? err.message : String(err);
      if (now) set({ refine: { ...now, busy: false, stage: null, error: msg } });
      appendLog(set, `  local refinement failed: ${msg}`);
    }
  },

  closeRefine() {
    const s = get();
    if (!s.refine && !s.refineOffer) return;
    set({ refine: null, refineOffer: null });
    // Hand the exaggeration back exactly as it was found.
    if (s.refinePrevDeform !== null) {
      const prev = s.refinePrevDeform;
      set({ refinePrevDeform: null });
      s.setDeformScale(prev);
    }
    sceneEvents.onRefineBox?.(null);
    sceneEvents.onRefineHull?.(null);
    restoreRefineLegend(set, get);
    void engine.clearRefine().catch(() => {});
  },

  async selectResult(id) {
    const cur = get();
    const e = cur.results.find((r) => r.id === id);
    if (!e || cur.busy) return;
    // The §20 criterion view (banded orange/blue, supports greyed) describes
    // the settings delivery. Any other result gets the plot the user had.
    if (e.kind !== "settings" && cur.criterionViewPrev) restoreCriterionView(set, get);
    // Envelope (worst case across steps): no stashed solution — render the
    // UNDEFORMED part colored by the reduced field. Always auto-fits (its range
    // differs from any single step).
    if (isEnvelope(e)) {
      set({ activeResultId: id, fieldRange: null, legendMin: null, legendMax: null });
      sceneEvents.onLegendRange?.(null, null);
      try {
        await showEnvelope(set, get, e);
      } catch (err) {
        set({ error: err instanceof Error ? err.message : String(err) });
      }
      return;
    }
    // Stepping through load cases of the SAME kind holds the color scale FIXED
    // so the steps stay visually comparable (a redder step really is more
    // stressed): pin the current range across the switch, pinning to what's on
    // screen now if it wasn't already. A KIND switch (or leaving the envelope)
    // auto-fits as before.
    const prev = cur.results.find((r) => r.id === cur.activeResultId);
    const stepSwitch = !!prev && !isEnvelope(prev) && prev.id !== e.id && prev.kind === e.kind;
    let pinMin: number | null = null;
    let pinMax: number | null = null;
    if (stepSwitch) {
      if (cur.legendMin !== null || cur.legendMax !== null) {
        pinMin = cur.legendMin;
        pinMax = cur.legendMax;
      } else {
        const r = currentLegendRange(cur);
        if (r) [pinMin, pinMax] = r;
      }
    }
    // Keep whatever plot the user is on (|u|, a component, or a stress/SF field)
    // across the switch.
    set({ activeResultId: id, fieldRange: null, legendMin: pinMin, legendMax: pinMax });
    sceneEvents.onLegendRange?.(pinMin, pinMax);
    try {
      // Swap the stashed solution in (instant) and re-deform the viewport.
      const displacements = await engine.activateResult(id);
      if (get().activeResultId !== id) return; // user switched again mid-fetch
      // The field + voxel caches belonged to the previously active result.
      session.invalidateSolution();
      // Only the optimized result in Part Topo mode is a solid body; every
      // other result renders on the part hull.
      const solidBody = e.kind === "optimized" && !!get().optSummary?.solid;
      sceneEvents.onResultSolid?.(solidBody);
      // Part Topo body: the original skin doesn't exist on the carved shape,
      // so its results always display on the (retained-cells) voxel hull.
      if (solidBody && get().resultSurface !== "voxel") {
        set({ resultSurface: "voxel" });
        sceneEvents.onResultSurface?.("voxel");
      }
      sceneEvents.onScalarField?.(null);
      // Modal mode shapes are mass-normalized (unit peak) and animate as a
      // symmetric ± swing; auto-start the animation when a mode is viewed (Q7).
      const modal = e.kind === "modal";
      sceneEvents.onModalAnim?.(modal);
      if (modal && !get().animateDeformed) {
        set({ animateDeformed: true });
        sceneEvents.onAnimateDeformed?.(true);
      }
      // Anchor the exaggeration on the lowest-deflection result so the scale
      // stays equal across switches (this result still uses its own buffer).
      // Modal modes are all unit-peak, so anchor them to 1 (independent of any
      // static results in the roster, which have real mm magnitudes).
      sceneEvents.onDisplacements?.(displacements, {
        maxDisplacement: modal ? 1 : referenceMaxDisp(get().results),
      });
      if (get().resultSurface === "voxel") {
        try {
          await session.loadVoxelResult();
        } catch {
          set({ resultSurface: "stl" });
          sceneEvents.onResultSurface?.("stl");
        }
      }
      try {
        // Re-fetch the SAME field for the newly-active solution (recomputes the
        // contour and the legend range from this result's data).
        await pushScalarField(set, get);
      } catch {
        // The retained field doesn't apply to this result — fall back to |u|.
        if (get().activeResultId === id) {
          set({ resultField: "u", fieldRange: null });
          sceneEvents.onScalarField?.(null);
          sceneEvents.onDispComponent?.(-1);
        }
      }
    } catch (err) {
      set({ error: err instanceof Error ? err.message : String(err) });
    }
  },

  async runCheck() {
    if (!get().model || !session.beginRun()) return;
    set({ busy: "Building analysis mesh…", error: null });
    try {
      await pushBcs(get);
      await logGridInfo(set);
      set({ busy: "Checking constraints…" });
      const report = await engine.check();
      set({ check: report, busy: null });
      const bad = report.components.find((c) => !c.constrained && c.mode);
      sceneEvents.onAnimateMode?.(bad?.mode ?? null);
      appendLog(
        set,
        report.ok
          ? `Check: OK — ${report.islandCount} ${report.islandCount === 1 ? "body" : "bodies"}, fully constrained` +
              (report.components[0] ? ` (λ ratio ${report.components[0].lambdaRatio.toExponential(1)})` : "")
          : `Check: UNDER-CONSTRAINED — ${report.islandCount} ${report.islandCount === 1 ? "body" : "bodies"}; ` +
              report.components
                .map((c, i) => `#${i + 1}: ${c.cells.toLocaleString()} voxels, ${c.constrained ? "ok" : "free"}`)
                .join(", ")
      );
    } catch (e) {
      const msg = e instanceof Error ? e.message : String(e);
      set({ busy: null, error: msg });
      appendLog(set, `Check failed: ${msg}`);
    } finally {
      session.endRun();
    }
  },

  async runSolve() {
    if (!get().model || !session.beginRun()) return;
    get().maybeShowSupport();
    // Build sim ignores structural BCs (its only "loads" are the per-layer
    // eigenstrain + the build plate), so it skips the multi-step path and the
    // under-constraint gate, and isn't retained as a switchable structural result.
    const buildsim = get().appMode === "buildsim";
    set({ busy: buildsim ? "Build sim — preparing…" : "Preparing solve…", error: null });
    sceneEvents.onAnimateMode?.(null);
    let stopResidualPoll = () => {};
    try {
      // Multiple load steps: solve them all (each manages its own residual poll
      // and result stash). Single step falls through to the byte-identical path.
      if (!buildsim && get().loadSteps.length > 1) {
        await solveAllSteps(set, get);
        return;
      }
      // Build sim ignores BCs and runs on its OWN coarse grid (built inside the
      // engine), so skip pushing BCs and the analysis-grid info/build here —
      // building the fine analysis grid is exactly the cost we're avoiding.
      if (!buildsim) {
        set({ busy: "Building analysis mesh…" });
        await pushBcs(get);
        await logGridInfo(set);
        set({ busy: "Checking constraints…" });
      }
      const report = buildsim ? null : await engine.check();
      if (report) set({ check: report });
      if (report && !report.ok) {
        const bad = report.components.find((c) => !c.constrained && c.mode);
        sceneEvents.onAnimateMode?.(bad?.mode ?? null);
        appendLog(set, "Solve aborted: model is under-constrained");
        set({
          busy: null,
          error:
            report.islandCount > 1
              ? `Model has ${report.islandCount} disconnected parts and is under-constrained — see the animated motion.`
              : "Model is under-constrained — the animation shows the free motion. Add or extend supports.",
        });
        return;
      }
      // Cache the voxel hull NOW (worker still free) so the Mesh view is
      // viewable during the blocking solve that follows.
      if (!buildsim) set({ busy: "Preparing mesh view…" });
      await prebuildMeshView(set, get);
      const st0 = get();
      const m = st0.material;
      const printed = st0.analyzeMode === "printed";
      const curve = st0.curves[st0.pattern];
      let printedSummary: PrintedSummary | null = null;
      let stats: SolveStats;
      let displacements: Float32Array;
      // Clear the old curve and stream the new one as the MGCG loop runs (the
      // engine reset its shared buffer when the solve call below was issued).
      // The residual poll doubles as a liveness ticker: the busy chip counts
      // the MGCG iterations so a long solve never looks stuck. (Build sim
      // narrates per layer instead — its residual buffer restarts every layer.)
      const solveBusy = buildsim ? null : printed ? "Solving as printed" : "Solving";
      if (solveBusy) set({ busy: `${solveBusy}…` });
      set({ solveResiduals: [] });
      stopResidualPoll = session.startResidualPoll((r) =>
        set(
          solveBusy
            ? { solveResiduals: r, busy: `${solveBusy} — iteration ${r.length}…` }
            : { solveResiduals: r }
        )
      );
      if (!buildsim && printed) {
        appendLog(
          set,
          `Solve as printed: ${m.name}, skin ${st0.perimeters}×${st0.lineWidth} mm solid, ` +
            `interior ${st0.printInfill}% ${st0.pattern} (E/E₀ = ${curve.coeff}·ρ^${curve.exponent}) …`
        );
        const out = await engine.solvePrinted({
          infillPct: st0.printInfill,
          exponent: curve.exponent,
          coeff: curve.coeff,
          perimeters: st0.perimeters,
          lineWidth: st0.lineWidth,
          topBottomLayers: st0.topBottomLayers,
          layerHeight: st0.layerHeight,
          anisotropic: st0.anisotropicInfill,
          tiRatios: activeTiRatios(st0),
        });
        stats = out.stats;
        displacements = out.displacements;
        printedSummary = {
          massGrams: out.stats.massGrams,
          massSolidGrams: out.stats.massSolidGrams,
          skinLayers: out.stats.skinLayers,
          compositeSkin: out.stats.compositeSkin,
          infillPct: st0.printInfill,
          pattern: st0.pattern,
          perimeters: st0.perimeters,
          lineWidth: st0.lineWidth,
          minSf: null,
          sfGoverns: null,
        };
        appendLog(
          set,
          `  as printed: mass ${out.stats.massGrams.toFixed(1)} g of ${out.stats.massSolidGrams.toFixed(1)} g solid · ` +
            (out.stats.compositeSkin
              ? `skin spans ${out.stats.skinLayers.toFixed(2)} cell layers (composite blend)`
              : `skin resolved by ${out.stats.skinLayers} cell layer${out.stats.skinLayers === 1 ? "" : "s"}`)
        );
      } else if (buildsim) {
        // Eigenstrain shrinks from the ONE active Properties material. With
        // thermal data (tLock + cte) they derive from physics (CTE × lock→room
        // cooling) and the temperature ladder is enabled; without it the raw
        // material shrink is sent with no temperatures (legacy path).
        // Transverse isotropy: in-plane (XY) vs through-layer (Z).
        const mat = st0.material;
        const phys = shrinkFromPhysics(mat, ROOM_TEMP_C);
        const shrink = phys ? phys.shrink : -Math.abs(mat.shrink);
        const shrinkZ = phys ? phys.shrinkZ : -Math.abs(mat.shrinkZ ?? mat.shrink);
        // Yield enables the plastic step that makes the released warp depend on
        // infill density (without it a uniform shrink releases density-blind).
        const yieldStrength = Math.max(0, mat.yieldStrength ?? 0);
        appendLog(
          set,
          `Build sim — ${mat.name}, shrink XY ${(Math.abs(shrink) * 100).toFixed(2)}% · Z ${(Math.abs(shrinkZ) * 100).toFixed(2)}% (${
            phys
              ? `physics: lock ${mat.tLock} °C → ${ROOM_TEMP_C} °C, bed ${st0.buildBedTemp} °C, chamber ${st0.buildChamberTemp} °C`
              : "material"
          }), ` +
            `${yieldStrength > 0 ? `yield ${yieldStrength} MPa (plastic)` : "elastic"}, ` +
            `${st0.buildState === "released" ? "released (off-bed)" : "on-bed"} state` +
            " — sequential inherent-strain warp + bed peel (coarse grid) …"
        );
        // Live preview on the VOXEL hull: only the printed (activated) cells,
        // jet-colored by |u|, with the displacement legend — so it reads like
        // the final result as it builds. True scale (×1) by default: warp is a
        // real mm quantity users compare against their printer/tolerances; the
        // legend's "exaggerated ×" control raises it on demand.
        const exag = 1;
        const previewStats = (maxU: number) =>
          ({
            iterations: 0,
            relResidual: 0,
            converged: true,
            maxDisplacement: maxU,
            seconds: 0,
            residuals: [],
            tol: get().solveTol,
          }) as SolveStats;
        // The live preview hull bakes the geometric exaggeration. Pin autoScale=1
        // so the legend reads exactly ×exag (autoScale·deformScale) and `stats` so
        // the legend even shows (it gates on viewMode==="deformed" && stats).
        set({
          busy: "Build sim — building coarse grid…",
          buildProgress: { done: 0, total: 0 },
          deformScale: exag,
          autoScale: 1,
          hasResult: true,
          viewMode: "deformed",
          resultField: "u",
          // Build sim is STL-only (its coarse grid ≠ the analysis voxels).
          resultSurface: "stl",
          stats: previewStats(0),
        });
        sceneEvents.onViewState?.("deformed", exag);
        sceneEvents.onPeelMap?.(null, null, 0); // clear any prior run's bed map
        const out = await engine.buildSim(
          {
            shrink,
            shrinkZ,
            state: st0.buildState,
            exaggeration: exag,
            yieldStrength,
            // All four temperatures together enable the ladder; a material
            // without thermal data sends none (legacy behavior).
            ...(phys && mat.tLock != null
              ? {
                  tLock: mat.tLock,
                  tBed: st0.buildBedTemp,
                  tChamber: st0.buildChamberTemp,
                  tFinal: ROOM_TEMP_C,
                }
              : {}),
          },
          (p, positions, mags) => {
            set({
              buildProgress: { done: p.done, total: p.total },
              // Per-layer narration; the strip shows the same numbers + %.
              busy: p.total > 0 ? `Build sim — printing layer ${p.done}/${p.total}…` : get().busy,
            });
            // Throttled frames carry the deformed active voxel hull + |u| — paint
            // it and keep the legend in sync with the running max.
            if (positions && positions.length > 0) {
              sceneEvents.onBuildActive?.(positions, mags);
              set({
                stats: previewStats(p.maxU),
                legendMin: 0,
                legendMax: p.maxU,
                fieldRange: { min: 0, max: p.maxU },
              });
              sceneEvents.onLegendRange?.(0, p.maxU);
            }
          }
        );
        // Tear down the preview; the final result renders via the deformed view.
        sceneEvents.onBuildActive?.(null);
        set({ buildProgress: null });
        displacements = out.displacements;
        // Final exaggeration: match the preview's GEOMETRIC ×exag. The scene's
        // autoScale = 0.08·diag/maxDisp, and the shown factor is autoScale·
        // deformScale, so deformScale = exag/autoScale. The displacement anchor
        // below MUST be this run's own max |u| (not referenceMaxDisp) or the
        // factor silently multiplies by buildMax/staticMin.
        const bb = get().model?.bbox;
        if (bb) {
          const diag = Math.hypot(bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]);
          const autoS = (0.08 * diag) / Math.max(out.stats.maxDisplacement, 1e-9);
          set({ deformScale: exag / autoS });
        }
        // Synthesize a SolveStats so the deformed view + dock render uniformly.
        stats = {
          iterations: out.stats.layers,
          relResidual: 0,
          converged: true,
          maxDisplacement: out.stats.maxDisplacement,
          seconds: out.stats.seconds,
          residuals: [],
          tol: get().solveTol,
        } as SolveStats;
        appendLog(
          set,
          `  coarse build grid ${out.stats.nx}×${out.stats.ny}×${out.stats.nz} (${Math.round(out.stats.cells / 1000)}k cells, h ${out.stats.h.toFixed(2)} mm) · ${out.stats.layers} layers · MGCG ${Math.round(out.stats.itersMean)} mean / ${out.stats.itersMax} max iters/layer · ${out.stats.seconds.toFixed(1)} s`
        );
        appendLog(
          set,
          `  stiffness/strain field: ${out.stats.densityAware ? "as-printed infill density (optimized)" : "solid hull — run the optimizer first to use the printed infill"}`
        );
        appendLog(
          set,
          `  warp |u|: bonded (on bed) ${out.stats.bondedMax.toExponential(2)} mm, released (off bed) ${out.stats.releasedMax.toExponential(2)} mm — showing ${st0.buildState} ×${exag}`
        );
        appendLog(
          set,
          `  bed peel: peak traction ${out.stats.peakLift.toFixed(3)} MPa (+Z), peak shear ${out.stats.peakShear.toFixed(3)} MPa — mesh-independent, uncalibrated indicator`
        );
        // Both states are now cached in the engine → enable instant switching.
        set({
          buildResult: {
            bondedMax: out.stats.bondedMax,
            releasedMax: out.stats.releasedMax,
            densityAware: out.stats.densityAware,
            peakLift: out.stats.peakLift,
            peakShear: out.stats.peakShear,
          },
        });
      } else {
        appendLog(set, `Solve solid: ${m.name} (E₀ ${m.e0} MPa, ν ${m.nu}) …`);
        const out = await engine.solve();
        stats = out.stats;
        displacements = out.displacements;
      }
      // Solve done — stop polling before publishing the exact final trace so a
      // late poll can't overwrite it with the (possibly capped) live snapshot.
      stopResidualPoll();
      session.invalidateSolution(); // stress fields + voxel result belong to the previous solution
      sceneEvents.onLegendRange?.(null, null);
      appendLog(
        set,
        `Solve ${stats.converged ? "converged" : "stopped at the iteration cap"}: ` +
          `${stats.iterations} MGCG iterations → rel. residual ${stats.relResidual.toExponential(1)} ` +
          `in ${stats.seconds.toFixed(1)} s · max |u| ${stats.maxDisplacement.toExponential(2)} mm`
      );
      set({
        stats,
        printedStats: printedSummary,
        solveResiduals: stats.residuals ?? [],
        solveTol: stats.tol ?? get().solveTol,
        hasResult: true,
        viewMode: "deformed",
        // The tail below (section volume, voxel hull, safety factors, stash)
        // still runs — keep the chip honest until it's done. Build sim has no
        // tail work worth narrating.
        busy: buildsim ? null : "Preparing result views…",
        resultField: "u",
        fieldRange: null,
        legendMin: null,
        legendMax: null,
        notice: stats.converged
          ? printedSummary && !printedSummary.compositeSkin && printedSummary.skinLayers === 1
            ? "The wall is only one voxel layer thick at this resolution — printed-mode results are coarse. Raise the resolution in Properties, or enable composite skin."
            : null
          : `Solver did NOT converge (stopped at the iteration cap, residual ${stats.relResidual.toExponential(1)}) — the results are unconverged and only indicative. See the caution in the results panel; a coarser resolution converges reliably.`,
      });
      sceneEvents.onScalarField?.(null);
      sceneEvents.onDisplacements?.(displacements, {
        // Build sim anchors on its OWN max |u|: its deformScale was derived
        // from that (shown = autoScale·deformScale = ×exag exactly). Anchoring
        // on the roster would multiply the factor by buildMax/staticMin.
        maxDisplacement: buildsim
          ? stats.maxDisplacement
          : referenceMaxDisp(get().results, stats.maxDisplacement),
      });
      sceneEvents.onViewState?.("deformed", get().deformScale);
      // Active section plane: fetch the volumetric payload for the capped
      // section (|u| colors are client-side, so nothing else re-pushes here).
      if (get().sectionOn) void pushScalarField(set, get);
      // Voxel result surface active: reload its hull for the new solution.
      if (get().resultSurface === "voxel") {
        try {
          await session.loadVoxelResult();
        } catch {
          set({ resultSurface: "stl" });
          sceneEvents.onResultSurface?.("stl");
        }
      }
      if (printedSummary) {
        // Min safety factors for the dock — both limits, so the dock can say
        // WHICH one governs. Fields are cached: picking them in the viewer
        // afterwards is instant.
        set({ busy: "Computing safety factors…" });
        const sf = await refreshMinSf(set, get);
        if (sf) {
          appendLog(
            set,
            `  min safety factor ${sf.minSf.toFixed(2)}× — ` +
              (sf.governs === "layer"
                ? `layer adhesion governs (σₜᶻ ${m.strengthZ} / τᶻ ${
                    m.shearStrengthZ ?? Math.round(0.6 * m.strengthZ * 10) / 10
                  } MPa vs layer tension+shear)`
                : `material governs (σₜ ${m.strength} MPa vs σᵥᴹ)`)
          );
        }
      }
      // Retain this solve as a switchable result (as-printed or solid baseline)
      // so the Results view can compare it against the optimized design. Build
      // sim shows live but isn't a switchable structural result.
      if (!buildsim) {
        const rid: ResultKind = printedSummary ? "asprinted" : "solid";
        try {
          await engine.stashResult(rid);
          const cur = get();
          const rows: [string, ProvVal][] = printedSummary
            ? [
                ["Infill", `${printedSummary.infillPct}% ${printedSummary.pattern}`],
                ["Skin", { v: printedSummary.lineWidth, kind: "length", prefix: `${printedSummary.perimeters} × ` }],
                ["Skin resolution", skinResLabel(printedSummary)],
                ["Material", cur.material.name],
                ["Mesh", meshLabel(cur)],
                [stats.converged ? "Solved" : "Stopped at cap", `${stats.iterations} it · ${stats.seconds.toFixed(1)} s`],
                ["Advisory", "homogenized · linear static"],
              ]
            : [
                ["Model", "fully dense E₀"],
                ["Material", cur.material.name],
                ["Mesh", meshLabel(cur)],
                [stats.converged ? "Solved" : "Stopped at cap", `${stats.iterations} it · ${stats.seconds.toFixed(1)} s`],
              ];
          upsertResult(set, get, {
            id: rid,
            kind: rid,
            loadStepId: cur.activeLoadStepId,
            loadStepName: activeStep(cur)?.name ?? "Load step",
            label: printedSummary
              ? `As printed · ${printedSummary.infillPct}% ${printedSummary.pattern}`
              : "Solid material",
            maxDisplacement: stats.maxDisplacement,
            massGrams: printedSummary ? printedSummary.massGrams : null,
            minSf: cur.printedStats?.minSf ?? null,
            converged: stats.converged,
            provTitle: printedSummary ? "As printed" : "Solid material",
            provRows: rows,
            epochs: { ...cur.resultEpochs },
          });
          set({ activeResultId: rid });
        } catch {
          // stash failed — the solve still shows, it just isn't switchable
        }
      }
      // §28.6: gaps this grid cannot resolve (build sim runs on its own grid).
      if (!buildsim) await reportThinGaps(set, get);
      set({ busy: null });
    } catch (e) {
      const msg = e instanceof Error ? e.message : String(e);
      if (/cancelled/i.test(msg)) {
        set({ busy: null, notice: "Solve stopped." });
        appendLog(set, "Solve cancelled by user");
      } else {
        set({ busy: null, error: msg });
        appendLog(set, `Solve failed: ${msg}`);
      }
    } finally {
      stopResidualPoll(); // also covers the error/cancel paths
      if (get().buildProgress) {
        // Build-sim cancel/error: drop the live preview + progress.
        sceneEvents.onBuildGhost?.(null);
        sceneEvents.onBuildActive?.(null);
        set({ buildProgress: null });
      }
      session.endRun();
    }
  },

  async runModal() {
    if (!get().model || !session.beginRun()) return;
    get().maybeShowSupport();
    set({ busy: "Building analysis mesh…", error: null });
    sceneEvents.onAnimateMode?.(null);
    let stopResidualPoll = () => {};
    try {
      const st0 = get();
      const m = st0.material;
      const printed = st0.analyzeMode === "printed";
      const free = st0.freeFree;
      const curve = st0.curves[st0.pattern];
      // Constrained modal binds to the FIRST load case's supports (one support
      // set; forces are ignored — the eigenproblem is force-free). Existing
      // per-load-case results stay untouched (modal lives in its own kind).
      const steps = st0.loadSteps;
      const firstStep = steps[0];
      await engine.setBcs(effectiveBcs(st0.bcs, firstStep));
      await logGridInfo(set);
      // Constrained modal needs a constrained part — reuse the under-constraint
      // gate (an under-constrained part has rigid-body ~0 Hz modes). Free-free
      // deliberately runs WITHOUT supports, so it skips this gate.
      if (!free) {
        set({ busy: "Checking constraints…" });
        const report = await engine.check();
        set({ check: report });
        if (!report.ok) {
          const bad = report.components.find((c) => !c.constrained && c.mode);
          sceneEvents.onAnimateMode?.(bad?.mode ?? null);
          appendLog(set, "Modal aborted: model is under-constrained");
          set({
            busy: null,
            error:
              "Model is under-constrained — add supports, or tick “Unconstrained (free-free)” to analyze the free part.",
          });
          return;
        }
      }
      set({ busy: "Preparing mesh view…" });
      await prebuildMeshView(set, get);
      // Remote point masses on the first step add their inertia to the modal
      // mass matrix (DESIGN §16) — call it out so the shifted frequencies are
      // explained. Applied forces are still ignored (the eigenproblem is force-free).
      const modalMasses = effectiveBcs(st0.bcs, firstStep).filter((b) => b.kind === "mass");
      const modalMassG = modalMasses.reduce((sum, b) => sum + (b.massGrams ?? 0), 0);
      const massNote = modalMasses.length
        ? ` · ${modalMasses.length} attached mass${modalMasses.length === 1 ? "" : "es"} ` +
          `(${modalMassG < 10 ? modalMassG.toFixed(1) : modalMassG.toFixed(0)} g) add inertia`
        : "";
      appendLog(
        set,
        `Modal analysis — ${st0.modalModeCount} mode${st0.modalModeCount === 1 ? "" : "s"}, ` +
          `${printed ? "as printed" : "solid"}, ${m.name}` +
          (free
            ? " — free-free (unconstrained, rigid-body modes dropped), undamped"
            : (steps.length > 1 ? ` (supports from "${firstStep.name}")` : "") +
              " — constrained, undamped") +
          massNote +
          " …"
      );
      // Live MGCG convergence trace (the nerd convergence plot) while the many
      // inner solves run. The first outer iteration carries the eigensolver
      // setup + a cold solve, so name it before the per-iteration ticker starts.
      set({ busy: "Modal — setting up eigensolver…", solveResiduals: [] });
      stopResidualPoll = session.startResidualPoll((r) => set({ solveResiduals: r }));
      const out = await engine.modalAnalysis(
        {
          numModes: st0.modalModeCount,
          solid: !printed,
          free,
          infillPct: st0.printInfill,
          exponent: curve.exponent,
          coeff: curve.coeff,
          perimeters: st0.perimeters,
          lineWidth: st0.lineWidth,
          topBottomLayers: st0.topBottomLayers,
          layerHeight: st0.layerHeight,
        },
        (p) => {
          // Per-outer-iteration progress: show how far along + the current f1.
          const f1 = p.freqs[0] != null ? ` · f1 ≈ ${p.freqs[0].toFixed(0)} Hz` : "";
          set({ busy: `Modal — iteration ${p.outer}/${p.maxOuter}${f1}` });
        }
      );
      stopResidualPoll();
      const { result, displacements } = out;
      session.invalidateSolution();
      appendLog(
        set,
        `Modal ${result.converged ? "converged" : "stopped at the iteration cap"} ` +
          `in ${result.seconds.toFixed(1)} s ` +
          `(${result.outerIters} outer iters, ${result.totalInnerIters} MGCG V-cycles): ` +
          result.modes.map((md, i) => `f${i + 1} ${md.freqHz.toFixed(1)} Hz`).join(", ")
      );
      // One ResultEntry per mode — each a synthetic "step" under kind "modal".
      // The mode shapes are already stashed in the engine (`modal::mode-i`); the
      // viewer's per-step selector switches them, reusing the deformed view.
      const cur = get();
      const kept = cur.results.filter((r) => r.kind !== "modal");
      const modalEntries: ResultEntry[] = result.modes.map((md, i) => ({
        id: md.id,
        kind: "modal",
        loadStepId: md.id,
        loadStepName: `Mode ${i + 1} · ${md.freqHz.toFixed(1)} Hz`,
        label: "Modal",
        maxDisplacement: 1, // mode shapes are mass-normalized to unit peak
        massGrams: null,
        minSf: null,
        converged: result.converged,
        provTitle: `Mode ${i + 1}`,
        provRows: [
          ["Frequency", `${md.freqHz.toFixed(1)} Hz`],
          ["Analysis", printed ? "modal · as printed" : "modal · solid"],
          ["Supports", free ? "free-free (unconstrained)" : steps.length > 1 ? firstStep.name : "load case"],
          ["Material", cur.material.name],
          ["Mesh", meshLabel(cur)],
          ["Shape", "mass-normalized (relative)"],
        ],
        epochs: { ...cur.resultEpochs },
      }));
      const roster = sortResults(
        withEnvelope([...kept, ...modalEntries], cur.loadSteps),
        cur.loadSteps
      );
      set({
        results: roster,
        activeResultId: modalEntries[0]?.id ?? null,
        hasResult: true,
        viewMode: "deformed",
        busy: null,
        resultField: "u",
        fieldRange: null,
        legendMin: null,
        legendMax: null,
        // Auto-start the animation when modal results come up (Q7).
        animateDeformed: true,
        notice: result.converged
          ? null
          : "Modal solve did not fully converge — the highest modes may be inaccurate. Lower the mode count or raise the resolution.",
      });
      // Mode 0 is live in the engine — show it deformed, animating as a ± swing.
      sceneEvents.onScalarField?.(null);
      sceneEvents.onModalAnim?.(true);
      sceneEvents.onAnimateDeformed?.(true);
      sceneEvents.onDisplacements?.(displacements, { maxDisplacement: 1 });
      sceneEvents.onViewState?.("deformed", get().deformScale);
      if (get().sectionOn) void pushScalarField(set, get); // section cap volume
      if (get().resultSurface === "voxel") {
        try {
          await session.loadVoxelResult();
        } catch {
          set({ resultSurface: "stl" });
          sceneEvents.onResultSurface?.("stl");
        }
      }
    } catch (e) {
      const msg = e instanceof Error ? e.message : String(e);
      if (/cancelled/i.test(msg)) {
        set({ busy: null, notice: "Modal analysis stopped." });
        appendLog(set, "Modal cancelled by user");
      } else {
        set({ busy: null, error: msg });
        appendLog(set, `Modal failed: ${msg}`);
      }
    } finally {
      stopResidualPoll();
      session.endRun();
    }
  },

  async runOrientationSweep() {
    const s = get();
    if (s.busy || s.orientProgress) return;
    const active = s.results.find((r) => r.id === s.activeResultId) ?? s.results[0];
    if (!active || active.kind === "modal") {
      set({ notice: "Run a solve first — Optimize Orientation reads its stress field." });
      return;
    }
    // Fold ALL real load steps of the active kind (§15 dec. 5 — a step's
    // delamination is fatal regardless of optimizer weight). Roster ids ARE
    // engine stash ids.
    const ids = s.results.filter((r) => r.kind === active.kind && !isEnvelope(r)).map((r) => r.id);
    get().clearOrientationPreview();
    const token = ++orientToken;
    set({ orientProgress: { done: 0, total: 1 }, orientSweep: null, orientSel: null });
    appendLog(
      set,
      `Optimize orientation — ±90° rotation X/Y sweep on ${active.kind}` +
        (ids.length > 1 ? ` (${ids.length} load steps, worst case)` : "")
    );
    try {
      const out = await engine.orientationSweep(ids, 5, (p) => {
        if (token === orientToken) set({ orientProgress: p });
      });
      if (token !== orientToken) return; // invalidated mid-sweep
      // Best orientation = the HIGHEST worst-case layer SF (each pixel is
      // already the min over cells; we want the max of those minima).
      let best = -Infinity;
      let bi = 0;
      out.scored.forEach((v, i) => {
        if (v > best) {
          best = v;
          bi = i;
        }
      });
      const center = out.scored[(out.scored.length - 1) / 2];
      set({
        orientSweep: {
          n: out.n,
          stepDeg: out.stepDeg,
          scored: out.scored,
          all: out.all,
          ids,
          materialSfMin: out.materialSfMin,
        },
        orientProgress: null,
      });
      appendLog(
        set,
        `  best rot X ${-90 + Math.floor(bi / out.n) * out.stepDeg}° / rot Y ` +
          `${-90 + (bi % out.n) * out.stepDeg}° — min layer SF ${best.toFixed(2)}× ` +
          `(as oriented ${center.toFixed(2)}×, material floor ${out.materialSfMin.toFixed(2)}×)`
      );
      // Land directly in the preview at the CURRENT orientation: undeformed
      // part, layer-SF coloring, legend labeled accordingly.
      void get().selectOrientation((out.n - 1) / 2, (out.n - 1) / 2);
    } catch (e) {
      if (token !== orientToken) return;
      set({ orientProgress: null, error: (e as Error).message ?? String(e) });
    }
  },

  async selectOrientation(ip, ir) {
    const sw = get().orientSweep;
    if (!sw) return;
    const entering = !get().orientSel;
    // The preview paints the LAYER SF — say so in the legend/kind selector
    // instead of leaving the previous field's label on a SF coloring.
    set({ orientSel: { ip, ir }, resultField: "sfz" });
    sceneEvents.onOrientationPreview?.(orientDir(-90 + ip * sw.stepDeg, -90 + ir * sw.stepDeg));
    if (entering) {
      // The recolor rides the deformed-view scalar path, but an orientation
      // preview shows the part UNDEFORMED (like the envelope): zero
      // displacements, and NO volumetric section field — the cap and its
      // interior extreme would keep showing the previous result's stale
      // volume (in its own units) under the layer-SF legend.
      if (get().viewMode !== "deformed") await get().setViewMode("deformed");
      sceneEvents.onSectionVolume?.(null);
      const model = get().model;
      if (model && get().resultSurface === "stl") {
        sceneEvents.onScalarField?.(null);
        sceneEvents.onDisplacements?.(new Float32Array(model.triCount * 9), {
          maxDisplacement: referenceMaxDisp(get().results),
        });
      }
    }
    orientFetchField(set, get);
  },

  clearOrientationPreview() {
    if (!get().orientSel) return;
    set({ orientSel: null });
    sceneEvents.onOrientationPreview?.(null);
    // Full restore (pose, displacements, field, legend) via re-activation.
    const id = get().activeResultId;
    if (id) void get().selectResult(id);
    else void pushScalarField(set, get);
  },

  setSettingsSfTarget(v) {
    const t = Math.min(9.5, Math.max(1, v));
    if (t === get().settingsSfTarget) return;
    // The landscape was swept against the old target — its feasible/infeasible
    // banding and its winner no longer mean anything.
    set({ settingsSfTarget: t, settingsSweep: null, settingsApplied: null });
  },

  async runSettingsSweep(full = false) {
    const st = get();
    if (!st.model || st.busy) return;
    if (st.bcs.length === 0) {
      set({ notice: "Add loads and supports first — the settings search scores them." });
      return;
    }
    // Each candidate is a full solve — hold the run lock so Solve/Optimize
    // can't queue behind (and narrate over) a search in flight.
    if (!session.beginRun()) return;
    const curve = st.curves[st.pattern];
    const token = ++settingsToken;
    const label = full ? "Solving the full settings map" : "Searching print settings";
    set({
      busy: `${label}…`,
      error: null,
      settingsProgress: { done: 0, total: 1 },
      settingsApplied: null,
      ...(full ? {} : { settingsSweep: null, settingsLive: null }),
    });
    try {
      // Same load-step registration as the optimizer (§13/§16): every INCLUDED
      // step is a case, and safety is the worst case over all of them.
      await pushSweepLoadCases(get);
      set({ busy: `${label}…` });
      appendLog(
        set,
        `Settings optimizer — lightest walls + infill for SF ≥ ${st.settingsSfTarget} ` +
          `(${st.sfMeasure === "both" ? "material & layer" : st.sfMeasure}), ` +
          `line width ${st.lineWidth} mm · layer ${st.layerHeight} mm · ${st.pattern}` +
          (full ? " — full map" : "")
      );
      const prev = full ? get().settingsSweep : null;
      // Live preview: the part recolors with each candidate's safety factor as
      // the search walks the settings. Undeformed (a candidate is not a result
      // yet) — the same staging the §15 orientation preview uses.
      let previewOn = false;
      const out = await engine.settingsSweep(
        {
          sfTarget: st.settingsSfTarget,
          sfMeasure: st.sfMeasure,
          exponent: curve.exponent,
          coeff: curve.coeff,
          lineWidth: st.lineWidth,
          layerHeight: st.layerHeight,
          mode: full ? "full" : "search",
          // Backfill only what the search left blank.
          skip: prev
            ? prev.candidates.map((c) => [c.wallIndex, c.densityIndex] as [number, number])
            : undefined,
        },
        (p, field) => {
          if (token !== settingsToken) return;
          if (p.phase === "begin") {
            // Draw the empty landscape immediately, seeded with whatever an
            // earlier pass already solved (the full-map backfill).
            set({
              settingsProgress: { done: 0, total: p.total },
              settingsLive: {
                walls: p.walls,
                densities: p.densities,
                target: p.target,
                cells: prev
                  ? prev.candidates.map((c) => ({
                      wallIndex: c.wallIndex,
                      densityIndex: c.densityIndex,
                      sf: c.sf,
                      massGrams: c.massGrams,
                      feasible: c.feasible,
                    }))
                  : [],
              },
            });
            return;
          }
          const live = get().settingsLive;
          set({
            settingsProgress: { done: p.done, total: p.total },
            busy:
              `${label} — ${p.wall} walls @ ${Math.round(p.density * 100)} % → ` +
              `SF ${p.sf.toFixed(2)}, ${p.massGrams.toFixed(1)} g`,
            settingsLive: live
              ? {
                  ...live,
                  cells: [
                    ...live.cells,
                    {
                      wallIndex: p.wallIndex,
                      densityIndex: p.densityIndex,
                      sf: p.sf,
                      massGrams: p.massGrams,
                      feasible: p.feasible,
                    },
                  ],
                }
              : live,
          });
          if (field && field.length > 0) {
            if (!previewOn) {
              previewOn = true;
              void enterSettingsPreview(set, get);
            }
            pushSettingsPreviewField(set, get, field);
          }
        }
      );
      if (token !== settingsToken) return; // invalidated mid-sweep
      const merged = mergeSweep(prev, out);
      set({ settingsSweep: merged, settingsLive: null, settingsProgress: null, busy: null });
      const w = merged.winner;
      appendLog(
        set,
        w
          ? `  ${merged.feasible ? "lightest feasible" : "best achievable"}: ${w.wall} wall${w.wall === 1 ? "" : "s"} · ` +
              `${Math.round(w.density * 100)} % infill · ${w.topBottomLayers} top/bottom layers — ` +
              `${w.massGrams.toFixed(1)} g at SF ${w.sf.toFixed(2)}` +
              ` (${merged.solves} solve${merged.solves === 1 ? "" : "s"}` +
              (merged.excludedCells > 0
                ? `, ${merged.excludedCells} cells excluded near rigid supports`
                : "") +
              ")"
          : "  no candidate solved"
      );
      if (merged.prunedWalls.length > 0) {
        appendLog(
          set,
          `  skipped ${merged.prunedWalls.join(", ")} wall${merged.prunedWalls.length === 1 ? "" : "s"} — ` +
            "already heavier than the best feasible print at any infill"
        );
      }
      if (merged.ceilingStop && w) {
        appendLog(
          set,
          `  stopped after one solve: ${w.wall} walls @ ${Math.round(w.density * 100)} % is the ` +
            "strongest print these settings can make, and it misses the target — " +
            "no lighter setting can hold it either. Change the geometry, the material, or the load."
        );
      }
      // The engine left the WINNER's field live: retain it as a real,
      // selectable result so the delivery can be inspected — plotted,
      // sectioned, compared — instead of taken on faith.
      if (w) await retainSettingsResult(set, get, merged, w);
      // Nothing to hand over: put the viewport back the way the live preview
      // found it rather than leaving a candidate's coloring on screen.
      else restoreCriterionView(set, get);
    } catch (e) {
      if (token !== settingsToken) return;
      restoreCriterionView(set, get); // stopped or failed — undo the preview
      set({
        settingsProgress: null,
        settingsLive: null,
        busy: null,
        error: (e as Error).message ?? String(e),
      });
    } finally {
      session.endRun();
    }
  },

  async applySettingsWinner() {
    const sw = get().settingsSweep;
    const w = sw?.winner;
    if (!sw || !w || get().busy) return;
    // Writing the print settings stales results (and would drop the map) —
    // keep the landscape, it is still the answer for THESE inputs.
    set({ analyzeMode: "printed" });
    get().setPerimeters(w.wall);
    get().setTopBottomLayers(w.topBottomLayers);
    get().setPrintInfill(Math.round(w.density * 100));
    set({ settingsSweep: sw, settingsApplied: null });
    appendLog(
      set,
      `Applied print settings: ${w.wall} perimeters · ${w.topBottomLayers} top/bottom layers · ` +
        `${Math.round(w.density * 100)} % ${get().pattern} — verifying as printed`
    );
    // §20 dec. 9: the delivery is verified by the STANDARD As-Printed solve,
    // under normal snap behavior. Snapping can move the grid (and with it the
    // wall resolution), so the criterion is re-measured on the final grid.
    await get().runSolve();
    if (get().error) return;
    try {
      // Read-only: `criterionSf` scores the result that is ALREADY live. It
      // must not re-push BCs — `clear_bcs` drops the engine's solution, which
      // would leave the run the user is looking at with no stress fields at all.
      const target = get().settingsSfTarget;
      const got = await engine.criterionSf(get().sfMeasure);
      const ok = got.sf >= target;
      set({
        settingsSweep: sw,
        settingsApplied: { wall: w.wall, densityPct: Math.round(w.density * 100), sf: got.sf, ok },
      });
      appendLog(
        set,
        `  verified as printed: SF ${got.sf.toFixed(2)} vs target ${target}` +
          (ok ? " — holds" : " — BELOW target after snapping; raise the infill or a wall")
      );
      await showCriterionField(set, get, got.worst);
    } catch {
      // Verification is advisory — a failure leaves the settings applied and
      // the panel simply shows no verified number.
    }
  },

  async runOptimize() {
    const st = get();
    if (!st.model || !session.beginRun()) return;
    get().maybeShowSupport();
    // Base label for the live iteration ticker; the pipeline's phase pushes
    // (assembly, verification, baselines, regions…) overwrite `busy` between
    // and after the iterations so the chip never freezes on one message.
    const solid = st.optMode === "solid";
    const actLabel = solid ? "Optimizing shape" : "Optimizing infill";
    set({
      busy: `${actLabel} — preparing…`,
      error: null,
      optProgress: null,
      optSummary: null,
      optMinSf: null,
      printedStats: null,
      optSeries: [],
    });
    sceneEvents.onAnimateMode?.(null);
    pushSymmetry(get); // editing aid — hide while the optimization runs
    try {
      // MULTI-LOAD (DESIGN §13): register every INCLUDED load step as a weighted
      // optimization case (the optimizer minimizes the weighted-sum compliance).
      // A single-step project — or one included step — keeps the single-load
      // path (active / sole step's BCs), byte-identical to before.
      await engine.clearLoadCases();
      // DESIGN §16 dec. 4: acceleration/gravity steps ARE optimized now — the
      // engine recomputes each case's design-dependent self-weight from the live
      // density every SIMP iteration (the worker snapshots the step's summed
      // accel into the load case). No accel ⇒ that path is inert (byte-identical).
      const included = st.loadSteps.filter((s) => s.includeInOptimize);
      // Any included acceleration step makes this a self-weight optimization, so
      // every design (optimized / uniform / solid) carries its OWN true weight in
      // the comparison (dec. 10) — noted once below.
      const selfWeight = included.some((s) => stepHasAccel(st.bcs, s));
      const multiLoad = st.loadSteps.length > 1 && included.length >= 2;
      if (multiLoad) {
        for (const step of included) {
          await engine.setBcs(effectiveBcs(st.bcs, step));
          await engine.addLoadCase(step.weight);
        }
        const wsum = included.reduce((a, s) => a + s.weight, 0) || 1;
        appendLog(
          set,
          `Multi-load optimize — weighted sum of ${included.length} load steps: ` +
            included.map((s) => `${s.name} ${Math.round((100 * s.weight) / wsum)}%`).join(" · ")
        );
      } else if (st.loadSteps.length > 1 && included.length === 1) {
        await engine.setBcs(effectiveBcs(st.bcs, included[0]));
      } else if (included.length === 0) {
        set({
          busy: null,
          error:
            "No load steps are included in the optimization — enable at least one in “Manage load steps”.",
        });
        return;
      } else {
        await pushBcs(get); // single step: the active (sole) step's BCs
      }
      if (selfWeight) {
        appendLog(
          set,
          "Self-weight is active — the optimizer recomputes each design's body load every " +
            "iteration (DESIGN §16); the comparison shows each design carrying its own true weight."
        );
      }
      set({ busy: "Building analysis mesh…" });
      await logGridInfo(set);
      // Cache the voxel hull NOW (worker still free) so the Mesh view is
      // viewable during the blocking optimization that follows.
      set({ busy: "Preparing mesh view…" });
      await prebuildMeshView(set, get);
      set({ busy: `${actLabel} — starting…` });
      const curve = st.curves[st.pattern];
      const binary = st.optMode === "binary";
      const match = st.goal === "match" && !solid;
      // Strength goal (DESIGN §17): available in ALL modes incl. Part Topo.
      const strength = st.goal === "strength";
      const freqGoal = st.goal === "frequency";
      const ls = st.levelSettings;
      const manual = !binary && !solid && ls.mode === "manual" && ls.manual.length >= 2;
      appendLog(
        set,
        solid
          ? `Optimize SOLID topology: keep ${st.budget}% of the material, ` +
              `material removed elsewhere — convergence when mean |Δρ| < 0.005 twice · ` +
              `optimizer SIMP-penalized p=3` +
              (st.selfSupport ? ` · self-supporting ≥ ${st.overhangDeg}° overhang` : "") +
              (st.symOn ? ` · symmetry plane ${symLabel(st.symNormal, st.symC)}` : "")
          : `Optimize (${binary ? `binary: ${ls.binaryFloorPct}% or solid` : manual ? `manual levels ${ls.manual.join("/")}%` : "graded, auto levels"}): ` +
              (match
                ? `match the stiffness of uniform ${st.budget}% — lightest design via budget secant`
                : strength
                  ? `reach safety factor ≥ ${st.sfTarget} (${st.sfMeasure === "both" ? "material & layer" : st.sfMeasure}) — ` +
                    `all-at-cap pre-flight, then lightest design via budget secant`
                  : freqGoal
                    ? `maximize the fundamental frequency at infill budget ${st.budget}% — ` +
                      `force-free (first load case's supports only), single pass`
                    : `infill budget ${st.budget}%`) +
              ` (${st.pattern}: E/E₀ = ${curve.coeff}·ρ^${curve.exponent}), ` +
              `skin ${st.perimeters}×${st.lineWidth} mm — convergence when mean |Δρ| < 0.005 twice` +
              (binary ? " · optimizer SIMP-penalized p=3" : "") +
              (st.selfSupport ? ` · self-supporting ${st.overhangDeg}°` : "") +
              (st.symOn ? ` · symmetry plane ${symLabel(st.symNormal, st.symC)}` : "")
      );
      let lastPass = 0;
      const out = await engine.optimize(
        {
          budgetPct: st.budget,
          exponent: curve.exponent,
          coeff: curve.coeff,
          perimeters: st.perimeters,
          lineWidth: st.lineWidth,
          smoothIters: st.smoothIters,
          nBins: st.nBins,
          floorPct: binary ? ls.binaryFloorPct : ls.floorPct,
          capPct: binary ? 100 : ls.capPct,
          levelsPct: binary ? [ls.binaryFloorPct, 100] : manual ? ls.manual : null,
          binary,
          solid,
          retainBc: st.retainBc,
          selfSupport: st.selfSupport,
          overhangDeg: st.overhangDeg,
          // Binary mode always pins the pattern (rectilinear/concentric) on the
          // modifiers AND the object-level general infill.
          solidPattern: binary ? st.solidPattern : null,
          // Match has no meaning in solid mode; strength works in all three
          // modes (§17 dec. 7).
          goal: solid && st.goal === "match" ? "budget" : st.goal,
          sfTarget: st.sfTarget,
          sfMeasure: st.sfMeasure,
          symmetry: st.symOn ? [...st.symNormal, st.symC] : null,
          topBottomLayers: st.topBottomLayers,
          layerHeight: st.layerHeight,
          // Auto = 4× line width (a robustly printable smallest rib); for an
          // isotropic material there is no line width — a fixed 2 mm smallest
          // machinable/printable member instead. 0 disables.
          minMemberMm: st.minMemberMm ?? (isIsotropic(st.material) ? 2 : 4 * st.lineWidth),
        },
        (p, density, skelPositions, skelIndices, skelDensity) => {
          // Buffer-less phase push: narrate the silent pipeline stage and bail —
          // there is no iteration payload to chart or preview.
          if ("phase" in p) {
            const txt = optPhaseText(p, solid);
            set({ busy: txt });
            appendLog(set, `  ${txt.replace(/…$/, "")}`);
            return;
          }
          set((s) => ({
            busy:
              `${actLabel} — iteration ${p.iteration}` +
              (p.passes > 1 ? ` (pass ${p.pass}/${p.passes})` : "") +
              "…",
            optProgress: {
              iteration: p.iteration,
              maxIter: p.maxIter,
              pass: p.pass,
              passes: p.passes,
              f1Hz: p.f1Hz,
            },
            optSeries: [
              ...s.optSeries,
              {
                // Global sample index: match mode runs several passes whose
                // iteration counters restart — charts want one x axis.
                it: s.optSeries.length + 1,
                compliance: p.compliance,
                massFrac: p.massFrac,
                meanInfill: p.meanInfill,
                change: p.change,
                meanChange: p.meanChange,
                innerIters: p.innerIters,
                innerRes: p.innerRes,
              },
            ],
          }));
          if (p.pass !== lastPass) {
            lastPass = p.pass;
            if (p.passes > 1) {
              appendLog(
                set,
                `pass ${p.pass}/${p.passes}: optimizing at budget ${(p.budgetNow * 100).toFixed(1)}%`
              );
            }
          }
          appendLog(
            set,
            `  ${p.passes > 1 ? `p${p.pass} ` : ""}it ${String(p.iteration).padStart(2)}: bᵀu ${p.compliance.toExponential(3)} N·mm · ` +
              `infill ${(p.meanInfill * 100).toFixed(1)}% · Δmax ${p.change.toFixed(3)} · ` +
              `Δmean ${p.meanChange.toFixed(4)} · CG ${p.innerIters}@${p.innerRes.toExponential(1)}`
          );
          if (get().viewMode !== "density") {
            set({ viewMode: "density" });
            sceneEvents.onViewState?.("density", get().deformScale);
          }
          sceneEvents.onVertexDensity?.(density ?? null);
          // Watch the optimized shape gain detail iteration by iteration.
          sceneEvents.onOptShape?.(skelPositions ?? null, skelIndices ?? null, skelDensity ?? null);
        }
      );
      appendLog(
        set,
        `Optimize ${out.summary.converged ? `converged in ${out.summary.iterations} iterations` : `stopped at the ${out.summary.iterations}-iteration cap`} ` +
          `(${out.summary.seconds.toFixed(1)} s) · ` +
          (out.summary.solid
            ? `retained volume ${(out.summary.meanInfill * 100).toFixed(1)}%`
            : `levels ${out.summary.bins.map((b) => `${Math.round(b.density * 100)}%`).join("/")} · mean infill ${(out.summary.meanInfill * 100).toFixed(1)}%`) +
          ` · mass ${out.summary.massGrams.toFixed(1)} g (${Math.round(out.summary.massFrac * 100)}% of solid)`
      );
      appendLog(
        set,
        `  verification: stiffness ${Math.round(out.summary.stiffnessVsSolid * 100)}% of solid · ` +
          (out.summary.solid
            ? `+${(out.summary.gainVsUniform * 100).toFixed(1)}% stiffer than the same material spread uniformly`
            : `+${(out.summary.gainVsUniform * 100).toFixed(1)}% stiffer than uniform ${Math.round(out.summary.meanInfill * 100)}% infill at equal weight`)
      );
      if (out.summary.goal === "strength") {
        const sm = out.summary;
        if (sm.sfFeasible === false) {
          appendLog(
            set,
            `  strength: target SF ${sm.sfTarget} is NOT reachable — best achievable is ` +
              `${(sm.sfBest ?? 0).toFixed(2)} with everything at the density cap. ` +
              ((sm.bindingSkinShare ?? 0) > 0.5
                ? `The binding region is mostly SKIN — infill can't fix this: reorient, add walls, or pick a stronger material.`
                : `The binding region is interior at the cap — raising the density cap may help.`)
          );
        } else {
          appendLog(
            set,
            `  strength: SF ${(sm.sfAchieved ?? 0).toFixed(2)} ≥ target ${sm.sfTarget} at ` +
              `mean infill ${(sm.meanInfill * 100).toFixed(1)}% (${sm.passes} passes; cap design reaches ${(sm.sfBest ?? 0).toFixed(2)})` +
              ((sm.sfPerStep?.length ?? 0) > 1
                ? ` · per step: ${sm.sfPerStep!.map((v) => v.toFixed(2)).join(" / ")}`
                : "")
          );
        }
        appendLog(
          set,
          "  note: SF targets are a design aid from preset/measured strengths and Gibson–Ashby " +
            "scaling — not a certified safety factor."
        );
      }
      if (out.summary.goal === "frequency") {
        const fm = out.summary;
        const f1 = fm.f1Hz ?? 0;
        const fu = fm.f1UniformHz ?? 0;
        const gain = (fm.f1GainVsUniform ?? 0) * 100;
        appendLog(
          set,
          `  frequency: f₁ = ${f1.toFixed(1)} Hz vs ${fu.toFixed(1)} Hz for uniform ` +
            `${Math.round(fm.meanInfill * 100)}% infill at equal weight (${gain >= 0 ? "+" : ""}${gain.toFixed(1)}%)`
        );
        // Binning is where a frequency gain most often evaporates: the graded
        // field the optimizer converged to may need more levels than the run
        // allowed. Say so rather than leaving the user to wonder why the
        // delivered number undershoots.
        const loss = (fm.f1BinningLoss ?? 0) * 100;
        if (loss > 2) {
          appendLog(
            set,
            `  note: quantizing to ${out.summary.bins.length} levels gave back ${loss.toFixed(1)}% of ` +
              `the optimizer's f₁ (continuous design reached ${(fm.f1DesignHz ?? 0).toFixed(1)} Hz) — ` +
              `more density levels would recover some of it.`
          );
        }
        if ((fm.f1IgnoredLoadCases ?? 0) > 0) {
          appendLog(
            set,
            `  note: free vibration is force-free — the other ${fm.f1IgnoredLoadCases} load case(s) ` +
              `were IGNORED. Only the first case's supports shaped this design.`
          );
        }
        appendLog(
          set,
          "  note: undamped natural frequency of the analyzed geometry — validate against a " +
            "measurement or FEA before relying on it."
        );
      }
      if (out.summary.goal === "match" && out.summary.massUniformRefGrams) {
        const saved = 1 - out.summary.massGrams / out.summary.massUniformRefGrams;
        appendLog(
          set,
          `  match: stiffness of uniform ${Math.round(out.summary.refUniformPct ?? 0)}% hit within ` +
            `${((out.summary.matchDeviation ?? 0) * 100).toFixed(1)}% in ${out.summary.passes} passes · ` +
            `${out.summary.massGrams.toFixed(1)} g vs ${out.summary.massUniformRefGrams.toFixed(1)} g uniform (−${(saved * 100).toFixed(0)}%)`
        );
      }
      const vis = out.regions.map(() => true);
      session.invalidateSolution(); // stress fields + voxel result belong to the previous solution
      sceneEvents.onLegendRange?.(null, null);
      set({
        resultField: "u",
        fieldRange: null,
        legendMin: null,
        legendMax: null,
        optSummary: out.summary,
        optProgress: null,
        busy: null,
        // Jump straight to the Export step with the Regions view active.
        activeStep: 6,
        viewMode: "infill",
        // converged:true here is the OPTIMIZER's design-stationarity, not the
        // binned verification solve's MGCG convergence (the engine hardcodes
        // that — see crates/filasim-wasm/src/lib.rs Solution after the opt loop).
        // The dock keys its non-convergence banner off optSummary.converged;
        // surfacing the verification residual needs the deferred wasm change.
        stats: {
          iterations: out.summary.iterations,
          relResidual: 0,
          converged: true,
          maxDisplacement: out.summary.maxDisplacement,
          seconds: out.summary.seconds,
        },
        hasResult: true,
        regionInfos: out.regions.map((r) => ({ density: r.density })),
        regionVisible: vis,
      });
      sceneEvents.onOptShape?.(null, null);
      sceneEvents.onVertexDensity?.(out.vertexDensity);
      void reportThinGaps(set, get); // §28.6, on the optimizer's grid
      // The result set after this run is: any surviving as-printed result plus
      // optimized + (infill modes) the uniform/solid baselines. Anchor the
      // exaggeration on the stiffest of those so switching keeps it equal.
      sceneEvents.onDisplacements?.(out.displacements, {
        maxDisplacement: referenceMaxDisp(
          get().results.filter((r) => r.kind === "asprinted"),
          Math.min(
            out.summary.maxDisplacement,
            out.summary.uniformMaxDisp ?? Infinity,
            out.summary.solidMaxDisp ?? Infinity
          )
        ),
      });
      // Part Topo: the body IS the result — drop the original envelope hull in
      // the result views so it doesn't moiré against the coincident body.
      sceneEvents.onResultSolid?.(out.summary.solid);
      if (out.summary.solid && get().resultSurface !== "voxel") {
        // The carved body has no STL skin — its results display on the
        // retained-cells voxel hull (loaded lazily on entering results).
        set({ resultSurface: "voxel" });
        sceneEvents.onResultSurface?.("voxel");
      }
      sceneEvents.onRegions?.(out.regions);
      sceneEvents.onRegionVisibility?.(vis);
      // Land in the Regions view. Part Topo / binary seed the isosurface density
      // at 50% (the export level); graded seeds a 25% cutaway for the density view.
      sceneEvents.onViewState?.("infill", get().deformScale);
      get().setDensityThreshold(out.summary.solid || out.summary.binary ? 50 : 25);
      // Re-arm the plane state (still hidden in result views; it shows again
      // when the user returns to a setup view on this step).
      pushSymmetry(get);
      // ---- retain the optimized design + its baseline solves as switchable
      // results. The equal-mass uniform and solid baselines were already solved
      // AND stashed by the optimizer (infill modes); the optimized solution is
      // stashed here. The set is rebuilt: keep any as-printed result, replace
      // the optimize-owned ones (drops baselines that solid mode doesn't keep).
      try {
        // MULTI-STEP projects evaluate the one optimized design under EVERY load
        // step so the Results roster carries them all (+ a worst-case envelope),
        // not just the optimizer's primary case (DESIGN §13). A single load step
        // keeps the byte-identical pre-load-step path.
        if (get().loadSteps.length > 1) await stashOptimizedMultiStep(set, get, out);
        else await stashOptimizedSingle(set, get, out);
        // Margin-of-safety comparison for the dock: min SF of each retained
        // design (worst load step for the optimized one).
        if (!out.summary.solid) {
          set({ busy: "Computing safety factors…" });
          await computeOptMinSf(set, get);
        }
        set({ busy: null });
      } catch {
        set({ busy: null });
        // stash failed — the optimized result still shows, it just isn't switchable
      }
    } catch (e) {
      sceneEvents.onOptShape?.(null, null);
      const msg = e instanceof Error ? e.message : String(e);
      if (/cancelled/i.test(msg)) {
        set({ busy: null, optProgress: null, notice: "Optimization stopped." });
        appendLog(set, "Optimization cancelled by user");
      } else {
        set({ busy: null, optProgress: null, error: msg });
        appendLog(set, `Optimize failed: ${msg}`);
      }
      pushSymmetry(get);
    } finally {
      session.endRun();
    }
  },

  setExportSlicer(slicer) {
    set({ exportSlicer: slicer });
  },

  consentDisclaimer() {
    set({ disclaimerOpen: false });
  },

  setDisclaimerSkipped(on) {
    set({ disclaimerSkipped: on });
    try {
      if (on) localStorage.setItem(SKIP_DISCLAIMER_KEY, "1");
      else localStorage.removeItem(SKIP_DISCLAIMER_KEY);
    } catch {
      // private mode: the checkbox still works for this session
    }
  },

  setSampleSkipped(on) {
    set({ sampleSkipped: on });
    try {
      if (on) localStorage.setItem(SKIP_SAMPLE_KEY, "1");
      else localStorage.removeItem(SKIP_SAMPLE_KEY);
    } catch {
      // private mode: the checkbox still works for this session
    }
  },

  openUnits(open) {
    set({ unitsOpen: open });
  },

  setUnitPreset(presetId) {
    const preset = PRESETS[presetId];
    if (!preset) return;
    applyUnitPrefs(set, get, { ...preset.units });
  },

  setUnit(kind, unitId) {
    if (!QUANTITIES[kind].units.some((u) => u.id === unitId)) return;
    applyUnitPrefs(set, get, { ...get().unitPrefs, [kind]: unitId });
  },

  async downloadThreeMf() {
    try {
      // Snapshot the current view as the plate thumbnail (null → placeholder).
      const thumbnail = sceneEvents.captureThumbnail?.() ?? null;
      const bytes = await engine.exportThreeMf(get().exportSlicer, thumbnail);
      const base = (get().fileName ?? "part").replace(/\.(stl|3mf)$/i, "");
      download(bytes, `${base}_smart_infill.3mf`, "model/3mf");
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
    }
  },

  async downloadStls() {
    try {
      const bytes = await engine.exportStls();
      const base = (get().fileName ?? "part").replace(/\.(stl|3mf)$/i, "");
      download(bytes, `${base}_modifiers.zip`, "application/zip");
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
    }
  },

  async downloadShape() {
    try {
      const bytes = await engine.exportSolidStl();
      const base = (get().fileName ?? "part").replace(/\.(stl|3mf)$/i, "");
      download(bytes, `${base}_optimized.stl`, "model/stl");
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
    }
  },

  async downloadPositionedThreeMf() {
    const s = get();
    // Part Topo's body IS the design — it prints solid. A plain analysis
    // exports the imported part with the print settings the solve assumed, so
    // what gets printed is what was checked; an analysis that ran on the
    // CAD-ideal solid (isotropic materials always do) assumed 100%.
    const optimized = s.optSummary?.solid === true;
    const dense = optimized || s.analyzeMode === "solid" || isIsotropic(s.material);
    try {
      const thumbnail = sceneEvents.captureThumbnail?.() ?? null;
      const bytes = await engine.exportPositionedThreeMf(
        s.exportSlicer,
        {
          baseDensity: dense ? 1 : s.printInfill / 100,
          perimeters: s.perimeters,
          topBottomLayers: s.topBottomLayers,
          optimized,
        },
        thumbnail
      );
      const base = (s.fileName ?? "part").replace(/\.(stl|3mf)$/i, "");
      download(bytes, `${base}_${optimized ? "optimized" : "positioned"}.3mf`, "model/3mf");
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
    }
  },

  setColorSteps(n) {
    const v = Math.max(COLOR_STEPS_MIN, Math.min(COLOR_STEPS_MAX, Math.round(n)));
    set({ colorSteps: v });
  },

  async downloadColorThreeMf() {
    const s = get();
    if (!s.activeResultId) return;
    const field = s.resultField;
    // The active contour range = user override (legendMin/Max) else the field's
    // auto range (fieldRange, |u| anchored at 0). Same numbers the legend shows.
    const fr = s.fieldRange;
    const lo = s.legendMin ?? fr?.min ?? null;
    const hi = s.legendMax ?? fr?.max ?? null;
    if (lo === null || hi === null || !(hi > lo)) {
      set({ error: "No contour range to band — open the result in the Results view first." });
      return;
    }
    const steps = Math.max(COLOR_STEPS_MIN, Math.min(COLOR_STEPS_MAX, Math.round(s.colorSteps)));
    // Bake the band colors from the SAME ramp the viewer paints: all result
    // fields use jet; safety factors flip it (red = critical low). The engine
    // cuts each triangle along the band iso-lines for sharp, watertight bands.
    const colors = bandHexColors(jet, field.startsWith("sf"), steps);
    try {
      const thumbnail = sceneEvents.captureThumbnail?.() ?? null;
      const bytes = await engine.exportColorThreeMf(field, lo, hi, steps, colors, thumbnail);
      const fname = (s.fileName ?? "part").replace(/\.(stl|3mf)$/i, "");
      download(bytes, `${fname}_${field}_color.3mf`, "model/3mf");
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
    }
  },

  async saveProject(includeResults) {
    const s = get();
    if (!s.model || !s.fileName) return;
    set({ busy: "Saving project…", error: null, notice: null });
    try {
      const transform = await engine.transformMatrix();
      const ext = /\.3mf$/i.test(s.fileName)
        ? "3mf"
        : /\.(step|stp)$/i.test(s.fileName)
          ? "step"
          : "stl";
      const manifest: ProjectManifest = {
        app: "filaSim",
        schemaVersion: PROJECT_SCHEMA,
        appVersion: APP_VERSION,
        fileName: s.fileName,
        transform,
        settings: collectSettings(s),
        step: s.stepInfo
          ? { meshstepVersion: s.stepInfo.meshstepVersion, opts: s.stepInfo.opts, sha256: s.stepInfo.sha256 }
          : undefined,
        activeBodies:
          assemblyCache?.kind === "step" && assemblyCache.activeMask.some((a) => !a)
            ? assemblyCache.activeMask.flatMap((a, d) =>
                a ? [assemblyCache!.step!.solidEntityIds[d]] : []
              )
            : undefined,
        bcs: s.bcs.map((b) => {
          // Session-only assembly fields: origTris is a typed array (JSON-
          // hostile) and a paused BC reopens as a plain empty selection.
          const { origTris: _ot, bodyOff: _bo, ...rest } = b;
          return {
            ...rest,
            tris: Array.from(b.tris),
            // Whole-CAD-face selections additionally carry their entity ids —
            // the identity that survives a meshStep upgrade (DESIGN §18 M2).
            faceIds: s.stepInfo
              ? selectionFaceIds(b.tris, s.stepInfo.cadPatchIds, s.stepInfo.faceEntityIds)
              : undefined,
          };
        }),
        loadSteps: serializeLoadSteps(s.bcs, s.loadSteps),
        optSummary: s.optSummary,
        optMinSf: s.optMinSf,
        regionInfos: s.regionInfos,
        // Envelopes have no stashed buffer — they're re-derived on load.
        results: includeResults ? s.results.filter((r) => !isEnvelope(r)) : null,
        activeResultId: includeResults ? s.activeResultId : null,
      };
      const bytes = await engine.exportProject(JSON.stringify(manifest), `model.${ext}`, includeResults);
      const base = s.fileName.replace(/\.(stl|3mf|step|stp)$/i, "");
      download(bytes, `${base}.filasim`, "application/octet-stream");
      set({
        busy: null,
        notice: includeResults
          ? "Project saved — model, settings, and results embedded."
          : "Project saved — model, settings, and the optimized design (no FEA results).",
      });
    } catch (e) {
      set({ busy: null, error: e instanceof Error ? e.message : String(e) });
    }
  },

  async openProject(file) {
    set({ busy: "Opening project…", error: null, notice: null });
    try {
      const bytes = await file.arrayBuffer();
      const opened = await engine.openProjectModel(bytes);
      const mf = JSON.parse(opened.manifest) as ProjectManifest;
      if (mf.app !== "filaSim" || typeof mf.schemaVersion !== "number") {
        throw new Error("Not a filaSim project file.");
      }
      if (mf.schemaVersion > PROJECT_SCHEMA) {
        throw new Error("This project was saved by a newer version of filaSim — please update to open it.");
      }
      // STEP-model projects: the engine returned the embedded .step bytes;
      // re-tessellate through meshStep with the SAVED opts. Same meshStep
      // version + same opts ⇒ bit-identical mesh, so the manifest's
      // triangle-index selections remain valid. A version CHANGE invalidates
      // triangle indices (mesh layout is only stable within a version) but
      // not the CAD-face entity ids — those re-bind below (DESIGN §18 M2).
      let mi: LoadedModelData;
      let stepInfo: AppState["stepInfo"] = null;
      let stepStale = false;
      let stepCache: AssemblyCacheStep | null = null;
      let stepBodyNames: (string | null)[] = [];
      let stepTree: AssemblyTreeNode | null = null;
      let stepMask: boolean[] | undefined;
      if (opened.stepModel) {
        const { bytes: stepBytes, name: stepName } = opened.stepModel;
        const imp = await importStepWithProgress(stepBytes, set, mf.step?.opts);
        set({ busy: "Opening project…" });
        // Copies for the assembly cache — loadMesh transfers its arguments.
        stepCache = {
          positions: imp.positions.slice(),
          indices: imp.indices.slice(),
          faceOfTri: imp.faceOfTri.slice(),
          solidOfTri: imp.solidOfTri.slice(),
          solidEntityIds: imp.solidEntityIds,
          bytes: stepBytes.slice(0),
          faceColorIdx: imp.faceColorIdx,
          palette: imp.palette,
          openSolids: imp.openSolids,
        };
        stepBodyNames = imp.solidNames;
        stepTree = imp.structure;
        // Saved active-body filter (entity ids): the manifest's BC triangle
        // indices belong to the FILTERED mesh, so re-apply it before load.
        let loadArrays = {
          indices: imp.indices,
          faceOfTri: imp.faceOfTri,
          solidOfTri: imp.solidOfTri,
        };
        let filtered: { fi: Uint32Array; ff: Uint32Array } | null = null;
        if (Array.isArray(mf.activeBodies) && mf.activeBodies.length > 0) {
          const activeSet = new Set(mf.activeBodies);
          stepMask = Array.from(imp.solidEntityIds, (e) => activeSet.has(e));
          if (stepMask.some((a) => !a) && stepMask.some(Boolean)) {
            const f = filterStepTris(stepCache, stepMask);
            filtered = { fi: f.fi, ff: f.ff };
            loadArrays = { indices: f.fi.slice(), faceOfTri: f.ff.slice(), solidOfTri: f.fs };
          } else {
            stepMask = undefined;
          }
        }
        mi = await engine.loadMesh(
          imp.positions,
          loadArrays.indices,
          loadArrays.faceOfTri,
          loadArrays.solidOfTri,
          stepBytes,
          stepName
        );
        const cadPatchIds = mi.patchIds.slice();
        stepInfo = {
          meshstepVersion: imp.meshstepVersion,
          opts: imp.opts,
          sha256: imp.sha256,
          cadPatchIds,
          faceEntityIds: imp.faceEntityIds,
          faces: imp.faces,
          toWorld: IDENTITY_TRANSFORM.slice(),
          cadTriColors: filtered
            ? cadTriangleColors(cadPatchIds, stepCache.faceColorIdx, stepCache.palette)
            : cadTriangleColors(cadPatchIds, imp.faceColorIdx, imp.palette),
          ...(filtered
            ? (() => {
                const fe = computeFeatureEdges(stepCache!.positions, filtered.fi, filtered.ff);
                return { featureEdges: fe.segments, featureEdgeFaces: fe.segFace };
              })()
            : { featureEdges: imp.featureEdges, featureEdgeFaces: imp.featureEdgeFaces }),
        };
        // Hash mismatch "cannot happen" (the bytes embed verbatim) — treat it
        // like a version change rather than trusting stale indices.
        stepStale =
          !!mf.step &&
          (mf.step.meshstepVersion !== imp.meshstepVersion || mf.step.sha256 !== imp.sha256);
      } else {
        mi = opened.model;
      }
      const st = mf.settings;
      const model: LoadedModel = {
        positions: mi.positions,
        patchIds: mi.patchIds,
        patchCount: mi.patchCount,
        triCount: mi.triCount,
        bbox: mi.bbox as LoadedModel["bbox"],
        hasCadFaces: mi.hasCadFaces,
      };
      // Re-id the loads/supports so they can't collide with this session's
      // counter. On a stale STEP tessellation the saved triangle indices are
      // meaningless: whole-face selections re-derive their triangles from the
      // persisted CAD-face entity ids (stable across meshStep versions);
      // brush/partial selections lose their geometry and must be re-painted.
      let repaint = 0;
      const bcs: Bc[] = mf.bcs.map((b) => {
        const { faceIds, ...rest } = b;
        let tris: Uint32Array;
        if (stepStale && stepInfo) {
          if (faceIds && faceIds.length) {
            tris = trisForFaceIds(faceIds, stepInfo.cadPatchIds, stepInfo.faceEntityIds);
          } else {
            tris = new Uint32Array(0);
            if (b.tris.length > 0) repaint++;
          }
        } else {
          tris = Uint32Array.from(b.tris);
        }
        return { ...rest, id: `bc${++bcCounter}`, tris };
      });
      // Load steps remap their override keys onto the re-id'd BCs (above);
      // pre-feature files synthesize a single default step.
      const loadSteps = deserializeLoadSteps(bcs, mf.loadSteps);
      // §24: the project carries the VALUES it ran with. If they match the
      // active library set, that set stays active; otherwise the session runs
      // on "project values" (activeSetId null → built-in ratios, exactly what
      // pre-§24 projects used). Not persisted — opening an old project must
      // not overwrite the user's library selection.
      const projCurve = st.curves?.cubic ?? { ...DEFAULT_CURVES.cubic };
      const actSet = activePropertySet(get());
      const setMatchesProject =
        !!actSet &&
        actSet.curve.coeff === projCurve.coeff &&
        actSet.curve.exponent === projCurve.exponent;
      // Isotropic material ⇒ its derived internals are re-derived from yield
      // and the print-stack modes are structurally pinned to "solid" (the
      // saved values could predate the pin or be hand-edited).
      const projMat = normalizeMaterial(st.material);
      const projIso = isIsotropic(projMat);
      set({
        fileName: mf.fileName,
        model,
        stepInfo,
        isSample: false,
        segAngle: st.segAngle,
        segSource: st.segSource,
        material: projMat,
        materials: st.materials.map(normalizeMaterial),
        // A project saved before §22 may name a retired pattern (gyroid /
        // grid) and carry curves for it. Both are migrated to cubic rather
        // than rejected — the geometry and BCs are still perfectly good, and
        // the alternative is an unopenable file. The result banner below says
        // so; it must not swap the material model silently.
        curves: { cubic: projCurve },
        activeSetId: setMatchesProject ? get().activeSetId : null,
        levelSettings: st.levelSettings,
        resolution: st.resolution,
        customH: st.customH,
        pattern: migratePattern(st.pattern),
        perimeters: st.perimeters,
        lineWidth: st.lineWidth,
        topBottomLayers: st.topBottomLayers,
        layerHeight: st.layerHeight,
        printInfill: st.printInfill,
        snapVoxel: st.snapVoxel,
        compositeSkin: st.compositeSkin,
        // Pre-§22 projects have no flag; they were solved isotropic, so
        // default OFF on load rather than silently changing their results.
        anisotropicInfill: st.anisotropicInfill ?? false,
        smoothStress: st.smoothStress,
        // No longer switchable (2026-10-06): a project saved with either
        // display switch flipped opens with the fixed display.
        materialStress: true,
        surfaceRecovery: false,
        analyzeMode: projIso ? "solid" : st.analyzeMode,
        // Pre-temperature-ladder projects lack the temps (and older files may
        // carry a now-removed `buildMaterial` preset id — silently ignored;
        // the ONE Properties material drives the build sim).
        buildBedTemp: st.buildBedTemp ?? 60,
        buildChamberTemp: st.buildChamberTemp ?? 25,
        budget: st.budget,
        smoothIters: st.smoothIters,
        nBins: st.nBins,
        minMemberMm: st.minMemberMm,
        goal: st.goal,
        // Additive fields (absent in files saved before the strength goal).
        sfTarget: st.sfTarget ?? 2,
        sfMeasure: projIso ? "material" : (st.sfMeasure ?? "both"),
        // Additive (DESIGN §20; absent in files saved before the settings
        // optimizer) — the landscape itself is never saved, only its target.
        settingsSfTarget: st.settingsSfTarget ?? 2,
        optMode: projIso ? "solid" : st.optMode,
        retainBc: st.retainBc,
        selfSupport: st.selfSupport,
        overhangDeg: st.overhangDeg,
        symOn: st.symOn,
        symNormal: st.symNormal,
        symC: st.symC,
        solidPattern: st.solidPattern,
        exportSlicer: st.exportSlicer,
        resultSurface: st.resultSurface,
        bcs,
        activeBcId: null,
        loadSteps,
        activeLoadStepId: loadSteps[0].id,
        tool: "orbit",
        activeStep: 6,
        check: null,
        stats: null,
        hasResult: false,
        optSummary: null,
        optMinSf: null,
        results: [],
        activeResultId: null,
        resultEpochs: { ...ZERO_EPOCHS },
        regionInfos: [],
        regionVisible: [],
        densityThreshold: 0,
        resultField: "u",
        fieldRange: null,
        legendMin: null,
        legendMax: null,
        autoScale: 1,
        voxelInfo: null,
        voxelMeshReady: false,
      });
      session.invalidateSolution();
      // Push the saved physics + grid settings to the engine.
      const m = get().material;
      await engine.setMaterial(m.e0, m.nu, m.density, m.strength, m.strengthZ, m.shearStrengthZ);
      await pushResolution(get);
      await engine.setSnapWall(st.snapVoxel && !projIso ? st.perimeters * st.lineWidth : 0);
      await engine.setCompositeSkin(st.compositeSkin);
      await engine.setSmoothStress(st.smoothStress);
      // Session display setting, not part of the project manifest.
      await engine.setLayerShear(get().layerShear);
      await engine.setMaterialStress(true);
      await engine.setSurfaceRecovery(false);
      // Replay the saved orientation (clears the engine grid + opt; restore
      // rebuilds them), then push the loads/supports.
      if (Array.isArray(mf.transform) && mf.transform.length === 12) {
        const out = await engine.transform(mf.transform);
        const si = get().stepInfo;
        set({
          model: { ...get().model!, positions: out.positions, bbox: out.bbox as LoadedModel["bbox"] },
          stepInfo: si ? { ...si, toWorld: composeTransform(mf.transform, si.toWorld) } : si,
        });
      }
      // Push the active (first) load step's effective BCs — identical to `bcs`
      // for a single-step / pre-feature project.
      await engine.setBcs(effectiveBcs(bcs, loadSteps[0]));
      // Clear any stale overlays, then push the restored model + BC glyphs.
      sceneEvents.onScalarField?.(null);
      sceneEvents.onDisplacements?.(null, null);
      sceneEvents.onVertexDensity?.(null);
      sceneEvents.onRegions?.(null);
      sceneEvents.onOptShape?.(null, null);
      sceneEvents.onModelLoaded?.(get().model!);
      sceneEvents.onCadColors?.(get().cadColors ? (stepInfo?.cadTriColors ?? null) : null);
      void pushEdgeTopology(get);
      pushBcGlyphs(get, null);
      // Assembly component list — after the saved orientation replay so the
      // display→source walk sees the final pose. STEP re-applies the saved
      // active-body mask; STL/3MF projects embed the already-filtered mesh.
      set({ bodies: [], bodyTree: null, bodiesPending: false });
      await initAssembly(
        set,
        get,
        stepCache
          ? {
              kind: "step",
              name: mf.fileName,
              step: stepCache,
              names: stepBodyNames,
              tree: stepTree,
              mask: stepMask,
            }
          : { kind: "mesh", name: mf.fileName }
      );
      // Phase 2: restore the design + result buffers into the engine. On a
      // stale STEP tessellation the design/results were computed on a mesh
      // that no longer exists — restoring them would silently mis-map, so
      // skip and let the user re-run (the honest path).
      const restore = stepStale
        ? { restoredResults: [] as string[], hasDesign: false }
        : await engine.openProjectRestore();
      // Optimized design → store + scene (Density/Regions/export).
      if (restore.hasDesign && mf.optSummary) {
        set({
          optSummary: mf.optSummary,
          optMinSf: mf.optMinSf ?? null,
          regionInfos: mf.regionInfos,
          regionVisible: mf.regionInfos.map(() => true),
        });
        const { regions } = await engine.resmoothRegions(get().smoothIters);
        const vd = await engine.vertexDensity();
        sceneEvents.onResultSolid?.(!!mf.optSummary.solid);
        sceneEvents.onVertexDensity?.(vd);
        sceneEvents.onRegions?.(regions);
        sceneEvents.onRegionVisibility?.(get().regionVisible);
      }
      // Embedded FEA results → store + scene (deflection views + switcher).
      const haveResults = !!(mf.results && mf.results.length && restore.restoredResults.length);
      if (haveResults) {
        // Backfill the load-step fields for results saved before this feature
        // (always single-step → the sole step) so the roster type holds.
        const step0 = get().loadSteps[0];
        clearEnvelopeCache();
        const roster: ResultEntry[] = withEnvelope(
          sortResults(
            mf
              .results!.filter((r) => restore.restoredResults.includes(r.id))
              .map((r) => ({
                ...r,
                loadStepId: r.loadStepId ?? step0?.id ?? "",
                loadStepName: r.loadStepName ?? step0?.name ?? "Load step",
                epochs: { ...ZERO_EPOCHS },
              })),
            get().loadSteps
          ),
          get().loadSteps
        );
        const activeId =
          mf.activeResultId && roster.some((r) => r.id === mf.activeResultId)
            ? mf.activeResultId
            : (roster[0]?.id ?? null);
        set({ results: roster, activeResultId: activeId, hasResult: true });
        if (activeId) {
          const disp = await engine.activateResult(activeId);
          session.invalidateSolution();
          const activeKind = roster.find((r) => r.id === activeId)?.kind;
          sceneEvents.onResultSolid?.(activeKind === "optimized" && !!mf.optSummary?.solid);
          sceneEvents.onScalarField?.(null);
          sceneEvents.onDisplacements?.(disp, { maxDisplacement: referenceMaxDisp(roster) });
          if (get().resultSurface === "voxel") {
            try {
              await session.loadVoxelResult();
            } catch {
              set({ resultSurface: "stl" });
              sceneEvents.onResultSurface?.("stl");
            }
          }
        }
      }
      const landing: ViewMode = haveResults ? "deformed" : restore.hasDesign ? "density" : "setup";
      set({ busy: null, viewMode: landing });
      if (stepStale && stepInfo) {
        const rebound = bcs.filter((b) => b.tris.length > 0).length;
        set({
          notice:
            `This project was saved with meshStep ${mf.step?.meshstepVersion}; the app now runs ${stepInfo.meshstepVersion}, so the CAD mesh was rebuilt. ` +
            `${rebound} selection${rebound === 1 ? "" : "s"} re-bound to their CAD faces` +
            (repaint > 0
              ? `; ${repaint} painted selection${repaint === 1 ? "" : "s"} could not be recovered — re-paint ${repaint === 1 ? "it" : "them"}.`
              : ".") +
            " Saved results and the optimized design were not restored — re-run the analysis.",
        });
        appendLog(
          set,
          `meshStep ${mf.step?.meshstepVersion} → ${stepInfo.meshstepVersion}: mesh rebuilt, ${rebound} face-bound selection(s) recovered, ${repaint} lost`
        );
      }
      sceneEvents.onViewState?.(landing, get().deformScale);
      if (restore.hasDesign) get().setDensityThreshold(st.densityThreshold);
      if (landing === "deformed") await pushScalarField(set, get);
      appendLog(
        set,
        `Opened project "${mf.fileName}"` +
          (haveResults
            ? ` — ${restore.restoredResults.length} result${restore.restoredResults.length === 1 ? "" : "s"} restored`
            : restore.hasDesign
              ? " — optimized design restored (re-run Optimize to recompute deflection)"
              : "")
      );
    } catch (e) {
      const emsg = e instanceof Error ? e.message : String(e);
      // A cancelled STEP re-tessellation is the user's Stop, not an error.
      set({ busy: null, error: /cancelled/i.test(emsg) ? null : emsg });
    }
  },

  async setViewMode(mode) {
    if (mode === "mesh") {
      const prev = get().viewMode;
      set({ viewMode: "mesh" });
      sceneEvents.onViewState?.("mesh", get().deformScale);
      // A run is in flight: the worker is blocked inside the solver and can't
      // build a fresh hull. Show the one cached at run start (prebuildMeshView)
      // — refreshView already made the voxel group visible — and don't queue a
      // request that would only resolve after the run (and overwrite its
      // status with a misleading "building mesh" message).
      if (get().busy) return;
      const first = !get().voxelMeshReady;
      if (first) set({ busy: "Building analysis mesh…", error: null });
      const ok = await refreshMeshView(set, get);
      if (first) set({ busy: null });
      if (!ok) {
        set({ viewMode: prev });
        sceneEvents.onViewState?.(prev, get().deformScale);
      }
      return;
    }
    // Leaving the mesh view: plane clipping owns sectioning again.
    sceneEvents.onVoxelCutActive?.(false);
    set({ viewMode: mode });
    sceneEvents.onViewState?.(mode, get().deformScale);
    // The bed-peel heatmap belongs only to the deformed result view.
    if (mode !== "deformed") {
      sceneEvents.onPeelMap?.(null, null, 0);
    } else if (get().resultSurface !== "voxel" && get().hasResult) {
      // STL deformed view: re-assert the active field (repaints peel/stress).
      void pushScalarField(set, get);
    }
    // Entering results with the voxel surface chosen: (re)load lazily —
    // an optimize lands on the density view, so the hull may be stale.
    if (mode === "deformed" && get().resultSurface === "voxel" && !session.isVoxelLoaded) {
      session
        .loadVoxelResult()
        .then(() => pushScalarField(set, get))
        .catch(() => {
          set({ resultSurface: "stl" });
          sceneEvents.onResultSurface?.("stl");
        });
    }
  },

  setWireframe(on) {
    set({ wireframe: on });
    sceneEvents.onWireframe?.(on);
  },

  async showGapVoxels() {
    if (!get().gapAlert || get().busy) return;
    await get().setViewMode("mesh");
    if (get().viewMode !== "mesh") return;
    try {
      const { centers, h } = await engine.gapCells();
      if (!get().gapAlert) return; // dismissed or re-solved meanwhile
      sceneEvents.onGapCells?.(centers, h);
      const n = centers.length / 3;
      set({ gapShown: n });
      appendLog(set, `  thin gap: ${n.toLocaleString()} voxels painted red in the Mesh view`);
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e) });
    }
  },

  dismissGapAlert() {
    sceneEvents.onGapCells?.(null, 0);
    set({ gapAlert: null, gapShown: null });
  },

  setSmoothShading(on) {
    set({ smoothShading: on });
    sceneEvents.onSmoothShading?.(on);
  },

  setFeatureEdges(on) {
    set({ featureEdges: on });
    sceneEvents.onFeatureEdges?.(on);
  },

  setCadColors(on) {
    set({ cadColors: on });
    sceneEvents.onCadColors?.(on ? (get().stepInfo?.cadTriColors ?? null) : null);
  },

  setEdgeAngle(deg) {
    const d = Math.min(89, Math.max(1, Math.round(deg)));
    set({ edgeAngle: d });
    sceneEvents.onEdgeAngle?.(d);
  },

  setDeformScale(s) {
    set({ deformScale: s });
    sceneEvents.onViewState?.(get().viewMode, s);
  },

  setAnimateDeformed(on) {
    set({ animateDeformed: on });
    sceneEvents.onAnimateDeformed?.(on);
  },

  async setResultField(kind) {
    // The custom scale belongs to the previous field.
    set({ resultField: kind, legendMin: null, legendMax: null });
    sceneEvents.onLegendRange?.(null, null);
    sceneEvents.onShowExtremes?.(get().showExtremes, fieldUnit(kind));
    try {
      await pushScalarField(set, get);
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e), resultField: "u", fieldRange: null });
      sceneEvents.onScalarField?.(null);
    }
  },

  async setResultSurface(surface) {
    if (get().resultSurface === surface) return;
    // The Part Topo body has no STL skin to map results onto — voxels only.
    if (surface === "stl" && resultIsSolidBody(get())) return;
    if (surface === "surface" && surfaceResultBlockedReason(get()) !== null) return;
    set({ resultSurface: surface });
    try {
      if (surface === "voxel") {
        await session.loadVoxelResult();
      }
      sceneEvents.onResultSurface?.(surface);
      // The scalar field is sized per surface — re-push for the active one.
      await pushScalarField(set, get);
    } catch (e) {
      set({ error: e instanceof Error ? e.message : String(e), resultSurface: "stl" });
      sceneEvents.onResultSurface?.("stl");
    }
  },

  setLegendRange(min, max) {
    if (min !== null && max !== null && !(max > min)) return; // ignore inverted
    set({ legendMin: min, legendMax: max });
    sceneEvents.onLegendRange?.(min, max);
  },

  fitLegend() {
    // Rescale (and pin) the legend to the CURRENT step's data — the shared-scale
    // escape hatch when one load case dwarfs the others.
    //
    // With a local refinement on screen, "visible" means THE BOX: the part
    // around it is ghosted, and fitting to the whole part's range is what leaves
    // the refinement a flat block of one colour — the range across a few
    // millimetres is a fraction of the range across the part (§27 dec. 15 keeps
    // both surfaces on ONE scale, so fitting the box rescales both).
    const s = get();
    if (s.refine?.range) {
      const [lo, hi] = s.refine.range;
      set({ legendMin: lo, legendMax: hi });
      sceneEvents.onLegendRange?.(lo, hi);
      return;
    }
    const r = currentLegendRange(get());
    if (r) {
      set({ legendMin: r[0], legendMax: r[1] });
      sceneEvents.onLegendRange?.(r[0], r[1]);
    } else {
      set({ legendMin: null, legendMax: null });
      sceneEvents.onLegendRange?.(null, null);
    }
  },

  setShowExtremes(on) {
    set({ showExtremes: on });
    sceneEvents.onShowExtremes?.(on, fieldUnit(get().resultField));
  },

  toggleSection() {
    const on = !get().sectionOn;
    set({ sectionOn: on });
    sceneEvents.onSectionState?.(on);
    // Mesh view sections by dropping whole cells, not by plane-clipping.
    if (get().viewMode === "mesh") void refreshMeshView(set, get);
    // Result views: (re)push the field so the volumetric section payload is
    // fetched for the cap (displacement fields skip it while the plane is off).
    if (on && get().viewMode === "deformed" && get().hasResult) {
      void pushScalarField(set, get);
    }
  },

  flipSection() {
    sceneEvents.onSectionFlip?.();
  },

  setSectionAxis(axis) {
    sceneEvents.onSectionAxis?.(axis);
  },

  cancelRun() {
    if (!engine.canCancel) return;
    engine.cancel();
    appendLog(set, "Stop requested — halting at the next solver checkpoint…");
  },

  clearError() {
    set({ error: null, notice: null });
    // The under-constrained toast drives the rigid-body-motion animation;
    // dismissing the toast must stop the looping drift, not leave it running.
    sceneEvents.onAnimateMode?.(null);
  },
}));
