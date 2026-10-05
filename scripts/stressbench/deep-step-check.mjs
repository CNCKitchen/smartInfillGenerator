// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// DESIGN §28 end to end on a REAL STEP import, outside the browser, through
// the same pieces the app wires together:
//
//   1. the app's own stepConvert path (bundled meshStep) for the import;
//   2. the built wasm bundle: from_mesh, BCs by STEP entity id, solve;
//   3. the engine's refine_retess_request for the per-face plan (§28 dec. 8);
//   4. meshStep SOURCE (sibling repo, >= 0.1.2) for the re-tessellation;
//   5. the dense-id remap the store does, then set_refine_surface and
//      local_refine (§28 dec. 9) — and the same probe on the imported facets
//      for comparison.
//
//   node scripts/stressbench/deep-step-check.mjs <file.step> <fixedEntity> <loadEntity> <h> <x,y,z> <Fx,Fy,Fz> [ref] [meshStepSrc]
//   e.g. node scripts/stressbench/deep-step-check.mjs shaftWithGroove.step 54 56 0.5 25,5.5,0 11309.7,0,0 288.954

import { readFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const [SRC, FIXED, LOAD, H, AT, F, REF, MS] = process.argv.slice(2);
if (!AT || !F) {
  console.error("usage: deep-step-check.mjs <file.step> <fixedEntity> <loadEntity> <h> <x,y,z> <Fx,Fy,Fz> [ref] [meshStepSrc]");
  process.exit(1);
}
const { convertStepBytes } = await import(pathToFileURL(resolve(here, "../../web/src/engine/stepConvert.ts")).href);
const ms = await import(pathToFileURL(resolve(MS ?? resolve(here, "../../../meshStep/src/index.ts"))).href);
const wasm = await import(pathToFileURL(resolve(here, "../../web/src/wasm/filasim_wasm.js")).href);
await wasm.default({ module_or_path: readFileSync(resolve(here, "../../web/src/wasm/filasim_wasm_bg.wasm")) });

const nodeBytes = readFileSync(SRC);
const bytes = nodeBytes.buffer.slice(nodeBytes.byteOffset, nodeBytes.byteOffset + nodeBytes.byteLength);
const p = await convertStepBytes(bytes);
console.log(`import: ${p.indices.length / 3} tris, ${p.faceEntityIds.length} faces, opts ${JSON.stringify(p.opts)}, meshStep ${p.meshstepVersion}; re-tessellation by meshStep ${ms.VERSION}`);

const m = wasm.Model.from_mesh(p.positions, p.indices, p.faceOfTri, p.solidOfTri, "check");
m.set_material(200000, 0.3, 7.85, 500, 500);
m.set_voxel_size(Number(H));
const pid = m.patch_ids();
const trisOf = (entity) => {
  const out = [];
  for (let t = 0; t < pid.length; t++) if (p.faceEntityIds[pid[t]] === Number(entity)) out.push(t);
  return new Uint32Array(out);
};
m.add_fixed(trisOf(FIXED));
const [fx, fy, fz] = F.split(",").map(Number);
m.add_force(trisOf(LOAD), fx, fy, fz);
const st = JSON.parse(m.solve());
console.log(`global solve: converged ${st.converged}, max |u| ${st.maxDisplacement.toFixed(5)} mm`);
const [x, y, z] = AT.split(",").map(Number);

const probe = (label) => {
  const t0 = Date.now();
  const out = JSON.parse(m.local_refine(JSON.stringify({ x, y, z, halfCells: 8, refine: 4, cellCap: 8_000_000, kind: "vm", printed: null })));
  const d = out.deep;
  const vm = d.fields.find((f) => f.kind === "vm");
  const err = REF ? ` (${(((vm.value - Number(REF)) / Number(REF)) * 100).toFixed(1)} % vs ${REF})` : "";
  console.log(`${label}: surface ${d.surface}${d.surfaceNote ? " (" + d.surfaceNote + ")" : ""}, gate ${d.gateFired}, levels ${d.levels.map((l) => `h ${l.h.toFixed(4)} rho ${l.rhoCells === null ? "inf" : l.rhoCells.toFixed(2)} peak ${l.peak ? l.peak.value.toFixed(2) : "-"}`).join(" | ")}; A1eq vm ${vm.value.toFixed(2)}${err}, box cells ${vm.cell.toFixed(2)}, resolved ${d.resolved}, ${((Date.now() - t0) / 1000).toFixed(1)} s`);
  return out;
};

probe("imported facets ");

const req = JSON.parse(m.refine_retess_request(x, y, z, 8, 4, p.opts.normalDeviation, p.opts.maxEdge));
console.log("retess request:", req.map((o) => `face ${o.face} (entity ${p.faceEntityIds[o.face]}): rho ${o.rhoMm.toFixed(3)} mm, h ${o.hTarget.toFixed(4)}, ${o.normalDev.toFixed(2)} deg, maxEdge ${o.maxEdge.toFixed(3)}`).join("; "));
const overrides = {};
for (const o of req) overrides[p.faceEntityIds[o.face]] = { normalDeviation: o.normalDev, maxEdge: Math.min(o.maxEdge, p.opts.maxEdge) };
const t1 = Date.now();
const text = new TextDecoder("iso-8859-1").decode(bytes);
const r2 = ms.importStep(text, { ...p.opts, faceOverrides: overrides });
const denseOf = new Map();
p.faceEntityIds.forEach((e, d) => denseOf.set(e, d));
const face = new Uint32Array(r2.faceOfTri.length);
for (let t = 0; t < face.length; t++) face[t] = denseOf.get(r2.faceOfTri[t]);
console.log(`re-tessellated: ${face.length} tris, open edges ${r2.diagnostics.openEdges}, ${((Date.now() - t1) / 1000).toFixed(1)} s`);
m.set_refine_surface(new Float32Array(r2.mesh.positions), r2.mesh.indices, face);
probe("re-tessellated  ");
m.free();
