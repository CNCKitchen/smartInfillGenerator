// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// stressbench robustness arm: tessellate the first N STEP models of a corpus
// directory (one .step per sub-directory, the ABC layout) through the app's
// own stepConvert path, write one KRSH per model and a manifest TSV with the
// meshStep diagnostics and timing. Failures are recorded, never skipped
// silently (fTetWild protocol: every attempted model has a class).
//
//   node scripts/stressbench/tess-corpus.mjs <corpusDir> <outDir> <N>

import { readFileSync, writeFileSync, mkdirSync, readdirSync, statSync } from "node:fs";
import { pathToFileURL, fileURLToPath } from "node:url";
import { dirname, resolve, join } from "node:path";
import { performance } from "node:perf_hooks";

const here = dirname(fileURLToPath(import.meta.url));
const { convertStepBytes } = await import(pathToFileURL(resolve(here, "../../web/src/engine/stepConvert.ts")).href);
const [DIR, OUT, NS] = process.argv.slice(2);
const N = Number(NS ?? 100);
mkdirSync(OUT, { recursive: true });
const subs = readdirSync(DIR).sort().slice(0, N);
const rows = ["name\tclass\tntri\tnface\topen_edges\tnonmanifold\tms\tbytes"];
for (const s of subs) {
  const d = join(DIR, s);
  let file = null;
  try {
    file = statSync(d).isDirectory() ? readdirSync(d).find((f) => /\.ste?p$/i.test(f)) : s;
  } catch {}
  if (!file) {
    rows.push(`${s}\tno-file\t0\t0\t0\t0\t0\t0`);
    continue;
  }
  const path = statSync(d).isDirectory() ? join(d, file) : d;
  const nb = readFileSync(path);
  const bytes = nb.buffer.slice(nb.byteOffset, nb.byteOffset + nb.byteLength);
  const t0 = performance.now();
  try {
    const p = await convertStepBytes(bytes);
    const ms = performance.now() - t0;
    const ntri = p.indices.length / 3;
    if (ntri === 0) {
      rows.push(`${s}\tempty\t0\t0\t0\t0\t${ms.toFixed(0)}\t${nb.length}`);
      continue;
    }
    const pos = p.positions, idx = p.indices;
    const head = new DataView(new ArrayBuffer(12));
    "KRSH".split("").forEach((c, i) => head.setUint8(i, c.charCodeAt(0)));
    head.setUint32(4, ntri, true);
    head.setUint32(8, p.faceEntityIds.length, true);
    const soup = new Float32Array(ntri * 9);
    for (let t = 0; t < ntri; t++) for (let k = 0; k < 3; k++) for (let c = 0; c < 3; c++) soup[9 * t + 3 * k + c] = pos[3 * idx[3 * t + k] + c];
    writeFileSync(join(OUT, `${s}.bin`), Buffer.concat([
      Buffer.from(head.buffer), Buffer.from(soup.buffer),
      Buffer.from(Uint32Array.from(p.faceOfTri).buffer), Buffer.from(new Float32Array(p.faceEntityIds.length).buffer),
    ]));
    const dg = p.diagnostics ?? {};
    const cls = dg.ok === false ? "mesh-defect" : "ok";
    rows.push(`${s}\t${cls}\t${ntri}\t${p.faceEntityIds.length}\t${dg.openEdges ?? 0}\t${dg.nonManifoldEdges ?? 0}\t${ms.toFixed(0)}\t${nb.length}`);
  } catch (e) {
    rows.push(`${s}\timport-error\t0\t0\t0\t0\t${(performance.now() - t0).toFixed(0)}\t${nb.length}`);
  }
}
writeFileSync(join(OUT, "manifest.tsv"), rows.join("\n") + "\n");
console.log(`tessellated ${subs.length} models -> ${OUT}`);
