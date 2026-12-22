// fea-reissner-plastic.csv replayed through WebAssembly. A plasticity model of the Reissner layer is a Rust trait
// implementation, which cannot cross the WebAssembly boundary, and Chrono has no concrete model; so this replay runs the
// elastic layer law through the Wasm material (the result of ComputeStress and ComputeStiffnessMatrix without internal
// data) and applies the generator's test model and Chrono's forward-difference tangent on top of the Wasm elastic stress.
// Tolerance as in the native test, declared before the comparison: max|a - b| <= 1e-11 max(1, max|expected|) per record.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createReissnerShell } from "../web/chrono.mjs";
import { check, rows, stats } from "./common/replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const shell = await createReissnerShell(wasm);

let layer;
const elastic = strain => shell.material(layer.spec, { zInf: layer.zInf, zSup: layer.zSup, angle: layer.angle, strain });
// The test model of the generator: the stress vector is scaled back to the length sy (1 + h acc).
function model(strain, acc) {
    const s = elastic(strain).stress;
    const l2 = k => s[k] * s[k] + s[k + 1] * s[k + 1] + s[k + 2] * s[k + 2];
    const norm = Math.sqrt(l2(0) + l2(3) + l2(6) + l2(9));
    const limit = layer.sy * (1.0 + layer.h * acc);
    if (norm <= limit) return { stress: s, acc, plastic: false };
    const f = limit / norm;
    return { stress: s.map(v => v * f), acc: acc + (norm - limit) / norm, plastic: true };
}
// ChPlasticityReissner::ComputeStiffnessMatrixElastoplastic.
function tangent(strain, acc) {
    const base = model(strain, acc);
    if (!base.plastic) return elastic(strain).stiffness;
    const k = new Array(144);
    const s0 = strain.slice();
    for (let i = 0; i < 12; i++) {
        s0[i] += 1e-6;
        const s1 = model(s0, acc).stress;
        for (let r = 0; r < 12; r++) k[12 * r + i] = (1.0 / 1e-6) * (s1[r] - base.stress[r]);
        s0[i] -= 1e-6;
    }
    return k;
}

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
        const m = model(strain, r[13]);
        assert.equal(m.plastic, r[14] === 1, `${label} plastic flag`);
        check(`${label} stress`, m.stress, r.slice(15, 27), 0, TOLERANCE);
        check(`${label} acc`, [m.acc], [r[27]], 0, TOLERANCE);
        check(`${label} K`, tangent(strain, r[13]), r.slice(28, 172), 0, TOLERANCE);
        const e = elastic(strain);
        check(`${label} elastic stress`, e.stress, r.slice(172, 184), 0, TOLERANCE);
        check(`${label} elastic K`, e.stiffness, r.slice(184, 328), 0, TOLERANCE);
    }
}
assert.deepEqual([counts[1], counts[3], counts[4], counts[5]], [3, 36, 3, 1]);
console.log(`fea-reissner-plastic: ${stats.compared} values, worst relative error ${stats.worst}`);
