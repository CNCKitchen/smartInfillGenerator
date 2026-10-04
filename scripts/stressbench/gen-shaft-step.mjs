// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

// stressbench T8 geometry: write a STEP for a stepped round shaft with a
// shoulder fillet by substituting parameters into the B-rep TOPOLOGY of
// `roundbarwithstep.step` (two end planes, big cylinder, shoulder plane,
// fillet torus, small cylinder — exactly the T8 topology). No CAD kernel is
// installed on the bench machine, so this is the scripted-CAD substitute: the
// file then goes through web/scripts/tessellate-step.mjs → KRSH, i.e. through
// the browser's own meshStep path, like the real T7 import.
//
//   node scripts/stressbench/gen-shaft-step.mjs <out.step> D d r xs L
//   (mm; xs = shoulder position, L = total length; axis +X, fixed end x=0)

import { readFileSync, writeFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const [OUT, D, d, r, xs, L] = process.argv.slice(2);
if (!L) {
  console.error("usage: gen-shaft-step.mjs <out.step> D d r xs L");
  process.exit(1);
}
const mm = (v) => Number(v) / 1000; // the template is in metres
const R = mm(D) / 2, rs = mm(d) / 2, rf = mm(r), x0 = mm(xs), len = mm(L);
if (!(rf < rs && rs + rf < R)) throw new Error("fillet does not fit");
let src = readFileSync(resolve(here, "../../roundbarwithstep.step"), "latin1");
const fmt = (v) => {
  let s = v.toPrecision(15).replace(/0+$/, "").replace(/\.$/, ".");
  if (!s.includes(".") && !s.includes("e")) s += ".";
  return s;
};
// Template values: R=0.006, rs=0.003, rf=0.001, rs+rf=0.004, x_shoulder=0.03,
// x_fillet_end=0.031, L=0.06, plus arbitrary on-surface points.
const subst = {
  "#12=TOROIDAL_SURFACE('',#92,0.004,0.001);": `#12=TOROIDAL_SURFACE('',#92,${fmt(rs + rf)},${fmt(rf)});`,
  "#13=CYLINDRICAL_SURFACE('',#86,0.003);": `#13=CYLINDRICAL_SURFACE('',#86,${fmt(rs)});`,
  "#14=CYLINDRICAL_SURFACE('',#91,0.006);": `#14=CYLINDRICAL_SURFACE('',#91,${fmt(R)});`,
  "#35=CIRCLE('',#83,0.006);": `#35=CIRCLE('',#83,${fmt(R)});`,
  "#36=CIRCLE('',#85,0.003);": `#36=CIRCLE('',#85,${fmt(rs)});`,
  "#37=CIRCLE('',#87,0.003);": `#37=CIRCLE('',#87,${fmt(rs)});`,
  "#38=CIRCLE('',#89,0.004);": `#38=CIRCLE('',#89,${fmt(rs + rf)});`,
  "#39=CIRCLE('',#90,0.006);": `#39=CIRCLE('',#90,${fmt(R)});`,
  "#118=CARTESIAN_POINT('',(0.,0.,0.003));": `#118=CARTESIAN_POINT('',(0.,0.,${fmt(R / 2)}));`,
  "#120=CARTESIAN_POINT('',(0.,0.,0.006));": `#120=CARTESIAN_POINT('',(0.,0.,${fmt(R)}));`,
  "#121=CARTESIAN_POINT('',(0.06,0.,0.0015));": `#121=CARTESIAN_POINT('',(${fmt(len)},0.,${fmt(rs / 2)}));`,
  "#122=CARTESIAN_POINT('',(0.06,0.,0.));": `#122=CARTESIAN_POINT('',(${fmt(len)},0.,0.));`,
  "#123=CARTESIAN_POINT('',(0.06,0.,0.003));": `#123=CARTESIAN_POINT('',(${fmt(len)},0.,${fmt(rs)}));`,
  "#124=CARTESIAN_POINT('',(0.0233120824614147,0.,0.));": `#124=CARTESIAN_POINT('',(${fmt((x0 + rf + len) / 2)},0.,0.));`,
  "#125=CARTESIAN_POINT('',(0.031,0.,0.));": `#125=CARTESIAN_POINT('',(${fmt(x0 + rf)},0.,0.));`,
  "#126=CARTESIAN_POINT('',(0.031,0.,0.003));": `#126=CARTESIAN_POINT('',(${fmt(x0 + rf)},0.,${fmt(rs)}));`,
  "#127=CARTESIAN_POINT('',(0.03,0.,0.0045));": `#127=CARTESIAN_POINT('',(${fmt(x0)},0.,${fmt((rs + rf + R) / 2)}));`,
  "#128=CARTESIAN_POINT('',(0.03,0.,0.));": `#128=CARTESIAN_POINT('',(${fmt(x0)},0.,0.));`,
  "#129=CARTESIAN_POINT('',(0.03,0.,0.004));": `#129=CARTESIAN_POINT('',(${fmt(x0)},0.,${fmt(rs + rf)}));`,
  "#130=CARTESIAN_POINT('',(0.03,0.,0.));": `#130=CARTESIAN_POINT('',(${fmt(x0)},0.,0.));`,
  "#131=CARTESIAN_POINT('',(0.03,0.,0.006));": `#131=CARTESIAN_POINT('',(${fmt(x0)},0.,${fmt(R)}));`,
  "#132=CARTESIAN_POINT('',(0.0233120824614147,0.,0.));": `#132=CARTESIAN_POINT('',(${fmt(x0 / 2)},0.,0.));`,
  "#133=CARTESIAN_POINT('',(0.031,0.,0.));": `#133=CARTESIAN_POINT('',(${fmt(x0 + rf)},0.,0.));`,
};
for (const [a, b] of Object.entries(subst)) {
  if (!src.includes(a)) throw new Error(`template line not found: ${a}`);
  src = src.replace(a, b);
}
src = src.replace("'Part Studio 1 - Part 1'", `'stressbench shaft D${D} d${d} r${r}'`);
writeFileSync(OUT, src, "latin1");
console.log(`wrote ${OUT}: D=${D} d=${d} r=${r} shoulder x=${xs} L=${L}`);
