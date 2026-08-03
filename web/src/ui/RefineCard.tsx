// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// DESIGN §27 — the local-refinement card: a floating instrument anchored to the
// point that was right-clicked, holding the box controls, the reading and the
// two diagnostics that say whether the reading may be believed.
//
// It is a READING, not a result: nothing here is stashed, saved or fed back
// into the safety factor the dock reports (§27 dec. 17).

import { useEffect, useRef } from "react";
import { useShallow } from "zustand/shallow";
import {
  REFINE_CELL_CAP,
  REFINE_HALF_MAX,
  REFINE_HALF_MIN,
  REFINE_TIERS,
  refineHeadlineKind,
  useStore,
  type RefineTier,
} from "../store";
import type { RefineField } from "../engine/EngineProtocol";
import { format } from "../units";

/** Card width; the position is clamped so it never leaves the viewport. */
const W = 296;
/** Gap from the viewport edge when docked. */
const PAD = 12;

/** Left edge of the 3D view — where the card docks before anyone drags it. Not
 *  on the picked point: the box is what the user is looking at, and a panel
 *  anchored to it lands squarely on top of it. Left, because the legend and the
 *  view-mode buttons own the top and the right. */
function dockLeft(): number {
  const view = document.querySelector(".viewer")?.getBoundingClientRect();
  return Math.max(PAD, Math.min((view?.left ?? 0) + PAD, window.innerWidth - W - PAD));
}

function label(kind: string): string {
  return kind === "sf" ? "Safety factor" : kind === "vm" ? "von Mises" : "σ₁ (max principal)";
}

/** Stresses go through the display-unit registry so the card reads in whatever
 *  unit the rest of the app is in; a safety factor is dimensionless. */
function stress(v: number): string {
  return format(v, "stress");
}

function value(f: RefineField): string {
  return f.kind === "sf" ? `${f.value.toFixed(2)}×` : stress(f.value);
}

function globalValue(f: RefineField): string {
  if (!Number.isFinite(f.global)) return "—";
  return f.kind === "sf" ? `${f.global.toFixed(2)}×` : stress(f.global);
}

function delta(f: RefineField): string {
  if (!Number.isFinite(f.deltaPct)) return "";
  return `${f.deltaPct >= 0 ? "+" : ""}${f.deltaPct.toFixed(1)} %`;
}

/** The right-click menu. Its only job is to be a confirmation step: taking the
 *  offer drops the displacement exaggeration to 0, and that is not something a
 *  stray right-click on the model should do. */
export function RefineMenu() {
  const offer = useStore((s) => s.refineOffer);
  const deformed = useStore((s) => s.deformScale !== 0);
  useEffect(() => {
    if (!offer) return;
    // Any press OUTSIDE the menu closes it (including the next right-click).
    // Tested on the target rather than relying on stopPropagation: this is a
    // window-level native listener, well above where React dispatches.
    const dismiss = (e: PointerEvent) => {
      if ((e.target as HTMLElement | null)?.closest(".refinemenu")) return;
      useStore.getState().dismissRefineOffer();
    };
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") useStore.getState().dismissRefineOffer();
    };
    window.addEventListener("pointerdown", dismiss);
    document.addEventListener("keydown", onKey);
    return () => {
      window.removeEventListener("pointerdown", dismiss);
      document.removeEventListener("keydown", onKey);
    };
  }, [offer]);
  if (!offer) return null;
  const left = Math.min(offer.screen.x + 2, window.innerWidth - 190);
  const top = Math.min(offer.screen.y + 2, window.innerHeight - 80);
  return (
    <div className="refinemenu" style={{ left, top }}>
      <button
        onClick={() => void useStore.getState().beginRefine(offer.at, offer.screen)}
      >
        Refine here
      </button>
      {deformed && (
        <div className="refinemenunote">shows the part undeformed while refining</div>
      )}
    </div>
  );
}

export function RefineCard() {
  const s = useStore(
    useShallow((s) => ({
      refine: s.refine,
      resultField: s.resultField,
      setRefineBox: s.setRefineBox,
      setRefineTier: s.setRefineTier,
      setRefineSurface: s.setRefineSurface,
      setRefineCardPos: s.setRefineCardPos,
      runRefine: s.runRefine,
      closeRefine: s.closeRefine,
    }))
  );
  const r = s.refine;
  const ref = useRef<HTMLDivElement>(null);

  // Mouse wheel over the card resizes the box (§27 dec. 3 — slider AND wheel).
  // Non-passive so the page never scrolls under it.
  useEffect(() => {
    const el = ref.current;
    if (!el || !r) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      void useStore
        .getState()
        .setRefineBox(useStore.getState().refine!.halfCells + (e.deltaY < 0 ? 1 : -1));
    };
    el.addEventListener("wheel", onWheel, { passive: false });
    return () => el.removeEventListener("wheel", onWheel);
  }, [r]);

  useEffect(() => {
    if (!r) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") useStore.getState().closeRefine();
    };
    document.addEventListener("keydown", onKey);
    return () => document.removeEventListener("keydown", onKey);
  }, [r]);

  if (!r) return null;
  const head = refineHeadlineKind(s.resultField);
  const res = r.result;
  const f = res?.fields.find((x) => x.kind === head) ?? null;
  const over = r.plan?.overCap ?? false;
  const left = Math.max(PAD, Math.min(r.card?.x ?? dockLeft(), window.innerWidth - W - PAD));
  // Undragged, the card is anchored by its BOTTOM edge: it grows upward as the
  // result fills it in, instead of running off the screen the way a top anchor
  // measured before the run does. Dragged, the top is honoured but clamped, and
  // `max-height` keeps a tall card inside the window either way.
  const place: React.CSSProperties =
    r.card === null
      ? { bottom: PAD }
      : { top: Math.max(PAD, Math.min(r.card.y, window.innerHeight - 60)) };

  // Drag by the header. Pointer capture, so it keeps tracking over the canvas
  // (which would otherwise swallow the move as an orbit).
  const onDragStart = (e: React.PointerEvent) => {
    if ((e.target as HTMLElement).closest("button")) return;
    const box = ref.current?.getBoundingClientRect();
    if (!box) return;
    const dx = e.clientX - box.left;
    const dy = e.clientY - box.top;
    const el = e.currentTarget as HTMLElement;
    el.setPointerCapture(e.pointerId);
    const move = (ev: PointerEvent) =>
      s.setRefineCardPos({ x: ev.clientX - dx, y: ev.clientY - dy });
    const up = () => {
      el.removeEventListener("pointermove", move);
      el.removeEventListener("pointerup", up);
    };
    el.addEventListener("pointermove", move);
    el.addEventListener("pointerup", up);
  };

  return (
    <div className="refinecard" ref={ref} style={{ left, ...place, width: W }}>
      <div className="refinehead" onPointerDown={onDragStart} title="Drag to move">
        <span className="refinetitle">Local refinement</span>
        <button className="refineclose" onClick={s.closeRefine} title="Close (Esc)">
          ✕
        </button>
      </div>

      {/* ---- the box ---- */}
      <div className="refinerow">
        <label htmlFor="refine-half">Box ±</label>
        <input
          id="refine-half"
          type="range"
          min={REFINE_HALF_MIN}
          max={REFINE_HALF_MAX}
          value={r.halfCells}
          disabled={r.busy}
          onChange={(e) => void s.setRefineBox(Number(e.target.value))}
        />
        <b>{r.halfCells} cells</b>
      </div>
      <div className="refinerow">
        <label>Refine to</label>
        <div className="refinetiers">
          {REFINE_TIERS.map((t) => (
            <button
              key={t}
              className={t === r.tier ? "on" : ""}
              disabled={r.busy}
              onClick={() => void s.setRefineTier(t as RefineTier)}
            >
              h/{t}
            </button>
          ))}
        </div>
      </div>
      <div className="refineest">
        {r.plan
          ? `${r.plan.cells.toLocaleString()} cells at ${r.plan.h.toFixed(3)} mm`
          : "sizing…"}
        {over && (
          <span className="refinebad">
            {" "}
            — over the {(REFINE_CELL_CAP / 1e6).toFixed(0)} M limit. Drop a tier or shrink the box.
          </span>
        )}
      </div>

      {!res && (
        <button
          className="refinerun"
          disabled={r.busy || over || !r.plan}
          onClick={() => void s.runRefine()}
        >
          {r.busy ? "Refining…" : "Refine here"}
        </button>
      )}

      {r.error && <div className="refinebad">{r.error}</div>}

      {/* ---- the reading ---- */}
      {res && f && (
        <>
          {/* §27 dec. 14: a box whose driven faces disagree with the global
              leads with the fix, and its number is greyed as provisional. */}
          {!res.diag.faceOk && (
            <div className="refinewarn">
              <b>Box too small.</b> The driven faces disagree with the global by{" "}
              {(100 * res.diag.faceStress).toFixed(0)} %. Enlarge the box.
            </div>
          )}
          {/* Which surface carries the colours. The part surface reads like the
              rest of the app; the sub-grid hull shows the mesh the number came
              from. Deliberately NOT labelled "STL / Voxels" — that is the
              viewport chip, which switches the whole PART's surface. */}
          <div className="refinerow">
            <label>Draw on</label>
            <div className="refinetiers">
              <button
                className={r.surface === "stl" ? "on" : ""}
                onClick={() => void s.setRefineSurface("stl")}
                title="The part's own surface, clipped to the box"
              >
                Part
              </button>
              <button
                className={r.surface === "voxel" ? "on" : ""}
                onClick={() => void s.setRefineSurface("voxel")}
                title="The refined sub-grid's own cells — the mesh the number was read off"
              >
                Cells
              </button>
            </div>
          </div>

          {/* ONE reading, not a pile of numbers. §27 dec. 11: the estimate and
              the conservative bound are the SAME peak read with and without
              surface recovery, so they are shown as the interval they are —
              and when the mesh does not fully resolve the feature the card says
              outright which end to quote. F3 only ever biases downward, which
              is the unconservative direction. */}
          {(() => {
            const banded = f.bound != null && f.quality && f.quality !== "resolved";
            return (
              <div className={`refinemain${res.diag.faceOk ? "" : " provisional"}`}>
                <div className="refinequant">{label(f.kind)}</div>
                <div className="refinevalue">
                  {value(f)}
                  {banded && <span className="refinerange"> → {stress(f.bound!)}</span>}
                </div>
                <div className="refinevs">
                  global read {globalValue(f)} · <b>{delta(f)}</b>
                </div>
                {banded ? (
                  <div className="refinequote">
                    estimate → bound (±{(100 * f.band!).toFixed(1)} %, {f.quality}) — the feature
                    is not fully resolved even here: <b>quote the bound</b>
                  </div>
                ) : (
                  f.band != null && (
                    <div className="refinequote">
                      ±{(100 * f.band).toFixed(1)} % discretization · {f.quality}
                    </div>
                  )
                )}
              </div>
            );
          })()}

          {/* §27 dec. 6: what the correction is made of. */}
          {res.attribution && (
            <div className="refinerow small">
              <label>Correction from</label>
              <b>
                resolution {res.attribution.resolutionPct >= 0 ? "+" : ""}
                {res.attribution.resolutionPct.toFixed(1)} %, walls{" "}
                {res.attribution.wallPct >= 0 ? "+" : ""}
                {res.attribution.wallPct.toFixed(1)} %
              </b>
            </div>
          )}
          {res.attribution?.disagree && (
            <div className="refinewarn">
              The two material models disagree by more than the correction itself — the cut faces
              sit in material the driver never saw. Enlarge the box.
            </div>
          )}

          {/* §27 dec. 7: a peak in infill is a continuum value at a scale far
              below the infill's own period — not the stress in any filament. */}
          {!f.inWall && (
            <div className="refinewarn">
              The peak sits in <b>infill</b>, not in a wall: a homogenized value at a scale below
              the infill's period. Not a filament stress.
            </div>
          )}
          {res.diag.peakNearFace && (
            <div className="refinewarn">
              The peak sits near a box face — the concentration may extend outside it. Enlarge or
              re-place the box.
            </div>
          )}

          {/* ---- diagnostics (§27 dec. 13/14) ---- */}
          <div className="refinediag">
            <div className="refinerow small">
              <label>Driver agreement</label>
              <b className={res.diag.driverSlip < 0.01 ? "ok" : "bad"}>
                {(100 * res.diag.driverSlip).toFixed(3)} %
              </b>
            </div>
            <div className="refinerow small">
              <label>Cut-face agreement</label>
              <b className={res.diag.faceOk ? "ok" : "bad"}>
                {(100 * res.diag.faceStress).toFixed(1)} %
              </b>
            </div>
            <div className="refinerow small">
              <label>Scored / greyed</label>
              <b>
                {res.diag.scoredCells.toLocaleString()} / {res.diag.excludedCells.toLocaleString()}
              </b>
            </div>
            <div className="refinerow small">
              <label>Solve</label>
              <b>
                {res.solve.iterations} iters{res.solve.converged ? "" : " (capped)"}
              </b>
            </div>
          </div>
          <div className="refinefoot">
            Grey = excluded from the reading (driven faces, supports). Colours show the estimate;
            hover and pinned values read the box, not the part behind it. ⤢ fits the legend to it.
            <br />A reading, not a result — nothing here changes the reported safety factor.
          </div>
        </>
      )}
    </div>
  );
}
