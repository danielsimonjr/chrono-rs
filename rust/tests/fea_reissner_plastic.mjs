// fea-reissner-plastic.csv replayed through WebAssembly. Chrono has no concrete plasticity model for the Reissner
// layer, so the generator derives a stress cap from ChPlasticityReissner; plasticMaterial runs the same model in Rust
// (StressCap): ComputeStressWithReturnMapping, the forward-difference ComputeStiffnessMatrixElastoplastic, the
// ChShellReissnerInternalData of the point and CreatePlasticityData, and the elastic dispatch without data.
// Tolerance as in the native test, declared before the comparison: max|a - b| <= 1e-11 max(1, max|expected|) per record.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createReissnerShell } from "../web/chrono.mjs";
import { check, rows, stats } from "./common/replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const shell = await createReissnerShell(wasm);

let layer;
const plastic = (strain, data) => shell.plasticMaterial(layer.spec, { zInf: layer.zInf, zSup: layer.zSup,
    angle: layer.angle, strain, plasticity: { yieldNorm: layer.sy, hardening: layer.h }, data });

const counts = {};
for (const [code, ...r] of await rows(new URL("fea-reissner-plastic.csv", import.meta.url))) {
    counts[code] = (counts[code] ?? 0) + 1;
    if (code === 1) {
        const p = r.slice(2, 10);
        const common = { density: 0, damping: 0, shearFactor: p[6], torqueFactor: p[7] };
        const spec = r[1] === 0
            ? { type: "isotropic", young: p[0], poisson: p[2], ...common }
            : { type: "orthotropic", ex: p[0], ey: p[1], nuXY: p[2], gXY: p[3], gXZ: p[4], gYZ: p[5], ...common };
        layer = { spec, sy: r[10], h: r[11], zInf: r[12], zSup: r[13], angle: r[14] };
    } else if (code === 3) {
        const label = `case ${r[0]} acc ${r[13]}`;
        const strain = r.slice(1, 13);
        const m = plastic(strain, { accumulated: r[13] });
        assert.equal(m.plastic, r[14] === 1, `${label} plastic flag`);
        check(`${label} stress`, m.stress, r.slice(15, 27), 0, TOLERANCE);
        check(`${label} acc`, [m.data.accumulated], [r[27]], 0, TOLERANCE);
        check(`${label} K`, m.stiffness, r.slice(28, 172), 0, TOLERANCE);
        // Without internal data the material takes the elastic path.
        const e = plastic(strain, null);
        assert.equal(e.data, null, `${label} no data`);
        assert.equal(e.plastic, false);
        check(`${label} elastic stress`, e.stress, r.slice(172, 184), 0, TOLERANCE);
    } else if (code === 4) {
        const data = plastic(new Array(12).fill(0), null).createData(r[1]);
        check(`case ${r[0]} data`, data.map(d => d.accumulated), r.slice(2, 2 + r[1]), 0, TOLERANCE);
    } else if (code === 5) {
        const m = plastic(new Array(12).fill(0), null);
        assert.deepEqual([m.returnTolerance, m.returnIterations], [r[0], r[1]]);
    }
}
assert.deepEqual([counts[1], counts[3], counts[4], counts[5]], [3, 36, 3, 1]);
// The elastic tangent of the dispatch without data matches the elastic material.
const strain = [1e-4, 0, 0, 0, 2e-4, 0, 0, 0, 0, 0, 0, 0];
const e = plastic(strain, null);
const ref = shell.material(layer.spec, { zInf: layer.zInf, zSup: layer.zSup, angle: layer.angle, strain });
assert.deepEqual(e.stiffness, Array.from(ref.stiffness));
// Rejections.
assert.throws(() => shell.plasticMaterial(layer.spec, { zInf: layer.zInf, zSup: layer.zSup, strain,
    plasticity: { yieldNorm: 0 } }), RangeError);
assert.throws(() => shell.plasticMaterial(layer.spec, { zInf: layer.zInf, zSup: layer.zSup, strain,
    plasticity: { yieldNorm: 1e3, hardening: -1 } }), RangeError);
assert.throws(() => shell.plasticMaterial(layer.spec, { zInf: layer.zInf, zSup: layer.zSup, strain,
    plasticity: { yieldNorm: 1e3, sy: 1 } }), RangeError);
assert.throws(() => plastic(strain, { accumulated: NaN }), RangeError);
assert.throws(() => plastic(strain.slice(1), null), RangeError);
console.log(`fea-reissner-plastic: ${stats.compared} values, worst relative error ${stats.worst}`);
