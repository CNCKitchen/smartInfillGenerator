// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// stressbench wasm mode: the same KRSH input as the native bench, run through
// the BUILT wasm bundle (web/src/wasm, i.e. what the browser executes), to
// measure wall time per phase and the linear-memory high-water mark. wasm
// linear memory never shrinks, so `memory.buffer.byteLength` after a phase IS
// the high-water mark up to that phase. Template: the §27 block of
// smoke-wasm.mjs. Run after `npm run wasm` when the API changes.
//
//   node scripts/stressbench/wasm-mode.mjs [krsh=roundbar.bin] [h=0.5,0.25]
//
// Prints one JSON line per (h, load case) and a markdown table.

import { readFileSync } from "node:fs";
import { performance } from "node:perf_hooks";
import init, { Model } from "../../web/src/wasm/filasim_wasm.js";

const args = Object.fromEntries(process.argv.slice(2).map((a) => a.split("=")));
const krsh = args.krsh ?? "roundbar.bin";
const hs = (args.h ?? "0.5,0.25").split(",").map(Number);
const wasmBytes = readFileSync(new URL("../../web/src/wasm/filasim_wasm_bg.wasm", import.meta.url));
const t00 = performance.now();
const wasm = await init({ module_or_path: wasmBytes });
const mem = () => wasm.memory.buffer.byteLength;
const tInit = performance.now() - t00;

// KRSH → unwelded soup (positions, indices, faceOfTri).
const b = readFileSync(krsh);
const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
if (String.fromCharCode(b[0], b[1], b[2], b[3]) !== "KRSH") throw new Error(`${krsh} is not KRSH`);
const ntri = dv.getUint32(4, true);
const positions = new Float32Array(ntri * 9);
for (let i = 0; i < ntri * 9; i++) positions[i] = dv.getFloat32(12 + 4 * i, true);
const faceOfTri = new Uint32Array(ntri);
for (let i = 0; i < ntri; i++) faceOfTri[i] = dv.getUint32(12 + 36 * ntri + 4 * i, true);
const indices = Uint32Array.from({ length: ntri * 3 }, (_, i) => i);
const solidOfTri = new Uint32Array(ntri);

// Reference S1 (stressbench E0.1, ν = 0.3).
const REF = { LC1: 65.897, LC2: 109.059, LC3: 29.831 };
const rows = [];
for (const h of hs) {
  for (const lc of ["LC1", "LC2", "LC3"]) {
    const m0 = mem();
    const t0 = performance.now();
    const m = Model.from_mesh(positions, indices, faceOfTri, solidOfTri, "roundbar");
    const tImport = performance.now() - t0;
    m.set_material(2400, 0.3, 1.24, 50, 35);
    m.set_voxel_size(h);
    // Working-mesh triangles of the two end caps, by position.
    const wp = m.positions();
    const nt = wp.length / 9;
    const cap = (x) => {
      const out = [];
      for (let t = 0; t < nt; t++) {
        let ok = true;
        for (let v = 0; v < 3; v++) if (Math.abs(wp[9 * t + 3 * v] - x) > 1e-6) ok = false;
        if (ok) out.push(t);
      }
      return Uint32Array.from(out);
    };
    m.add_fixed(cap(0));
    if (lc === "LC1") m.add_force(cap(60), 1000, 0, 0);
    else if (lc === "LC2") m.add_force(cap(60), 0, 50, 0);
    else m.add_moment(cap(60), 1000, 0, 0);
    const t1 = performance.now();
    const st = JSON.parse(m.solve());
    const tSolve = performance.now() - t1;
    const mSolve = mem();
    // Fillet = working-mesh triangles whose centroid sits strictly inside x ∈ (30, 31).
    const fil = [];
    for (let t = 0; t < nt; t++) {
      const cx = (wp[9 * t] + wp[9 * t + 3] + wp[9 * t + 6]) / 3;
      const cy = (wp[9 * t + 1] + wp[9 * t + 4] + wp[9 * t + 7]) / 3;
      const cz = (wp[9 * t + 2] + wp[9 * t + 5] + wp[9 * t + 8]) / 3;
      if (cx > 30.02 && cx < 30.98 && Math.hypot(cy, cz) < 4.0) fil.push(t);
    }
    // The WEB default is smoothStress: true (web/src/store.ts); the bare
    // Model defaults to false. Read both, report the web default.
    const rawNearest = m.result_field("s1");
    m.set_smooth_stress(true);
    const t2 = performance.now();
    const painted = m.result_field("s1");
    const tPaint = performance.now() - t2;
    let pk = -Infinity;
    let pkRaw = -Infinity;
    for (const t of fil) for (let v = 0; v < 3; v++) {
      if (painted[3 * t + v] > pk) pk = painted[3 * t + v];
      if (rawNearest[3 * t + v] > pkRaw) pkRaw = rawNearest[3 * t + v];
    }
    const t3 = performance.now();
    let shellPk = NaN;
    let tShell = NaN;
    try {
      const sh = m.surface_field("s1");
      tShell = performance.now() - t3;
      shellPk = -Infinity;
      // surface_field: one value per vertex like result_field (3 per triangle).
      const per = sh.length / nt;
      for (const t of fil) for (let v = 0; v < per; v++) {
        const x = sh[per * t + v];
        if (Number.isFinite(x) && x > shellPk) shellPk = x;
      }
    } catch (e) {
      tShell = performance.now() - t3;
    }
    // §27 local refinement at the reference hot spot (−y meridian).
    const t4 = performance.now();
    let refPk = NaN;
    try {
      const out = JSON.parse(m.local_refine(JSON.stringify({
        x: 30.77, y: -3.03, z: 0.0, halfCells: 8, refine: 4, cellCap: 8_000_000, kind: "s1", printed: null,
      })));
      refPk = out.fields.find((f) => f.kind === "s1").value;
    } catch (e) {
      refPk = NaN;
    }
    const tRefine = performance.now() - t4;
    const mEnd = mem();
    const row = {
      h, lc, cells: st.cells ?? st.solidCells ?? null, iters: st.iterations ?? st.iters ?? null,
      import_ms: +tImport.toFixed(1), solve_ms: +tSolve.toFixed(1), paint_ms: +tPaint.toFixed(1),
      shell_ms: +tShell.toFixed(1), refine_ms: +tRefine.toFixed(1),
      mem_before_MB: +(m0 / 2 ** 20).toFixed(1), mem_after_solve_MB: +(mSolve / 2 ** 20).toFixed(1),
      mem_highwater_MB: +(mEnd / 2 ** 20).toFixed(1),
      painted_err_pct: +(100 * (pk - REF[lc]) / REF[lc]).toFixed(2),
      unsmoothed_err_pct: +(100 * (pkRaw - REF[lc]) / REF[lc]).toFixed(2),
      shell_err_pct: +(100 * (shellPk - REF[lc]) / REF[lc]).toFixed(2),
      refine_err_pct: +(100 * (refPk - REF[lc]) / REF[lc]).toFixed(2),
    };
    console.log(JSON.stringify(row));
    rows.push(row);
    m.free();
  }
}
console.log(`\nwasm init ${tInit.toFixed(0)} ms; linear memory high-water ${(mem() / 2 ** 20).toFixed(1)} MB`);
console.log("\n| h | LC | solve ms | iters | paint ms | shell ms | refine ms | mem after solve MB | high-water MB | painted % | shell % | refine % |");
console.log("|---|---|---|---|---|---|---|---|---|---|---|---|");
for (const r of rows) {
  console.log(`| ${r.h} | ${r.lc} | ${r.solve_ms} | ${r.iters} | ${r.paint_ms} | ${r.shell_ms} | ${r.refine_ms} | ${r.mem_after_solve_MB} | ${r.mem_highwater_MB} | ${r.painted_err_pct} | ${r.unsmoothed_err_pct} | ${r.shell_err_pct} | ${r.refine_err_pct} |`);
}
