// ChElementHexaANCF_3813_9 with the Hencky strain formulation and J2, Drucker-Prager and Drucker-Prager-cap plasticity,
// replayed through WebAssembly from the CSV file of fea_ancf_3813_9_plastic.rs. Tolerance as in the native test, declared
// before the comparison: every record is compared as a whole, max|a - b| <= 1e-11 max(1, max|expected|, scale), with the
// scale of the internal forces the larger of the largest internal force of the case and the force of the yield stress on
// the face lengthY x lengthZ.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfHexa3813x9 } from "../web/chrono.mjs";
import { check, maxAbs, rows, stats } from "./common/replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const N = 33;

const all = (await rows(new URL("fea-ancf-3813-9-plastic.csv", import.meta.url))).map(([code, ...r]) => ({ code, r }));
const geometry = {};
for (const { code, r } of all) if (code === 2) geometry[r[0]] = { x0: r.slice(1, 34), dims: r.slice(34, 37) };
const scale = {};
for (const { code, r } of all) {
    if (code === 1) scale[r[0]] = Math.max(scale[r[0]] ?? 0, r[6] * geometry[r[0]].dims[1] * geometry[r[0]].dims[2]);
    if (code === 3) scale[r[0]] = maxAbs(scale[r[0]] ?? 0, r.slice(68, 101));
    if (code === 8) scale[r[0]] = maxAbs(scale[r[0]] ?? 0, r.slice(67, 100));
}

const laws = ["elastic", "j2", "druckerPrager", "cap"];
function settings(r) {
    const n = r[14];
    return {
        spec: { young: r[2], poisson: r[3], density: r[4], alpha: r[5] },
        formulation: {
            strain: "hencky", law: laws[r[1]], yieldStress: r[6], hardeningSlope: r[7], iterations: r[8], tolerance: r[9],
            friction: r[10], dilatancy: r[11], cone: r[12], capBeta: r[13], table: { x: r.slice(15, 15 + n), y: r.slice(15 + n, 15 + 2 * n) },
        },
    };
}

async function make(id, s) {
    const api = await createAncfHexa3813x9(wasm);
    const g = geometry[id];
    const e = api.element(g.x0, { ...s.spec, lengthX: g.dims[0], lengthY: g.dims[1], lengthZ: g.dims[2] });
    e.formulation(s.formulation);
    return e;
}

const specs = {};
const elements = {};
const counts = {};
const branches = new Set();
for (const { code, r } of all) {
    counts[code] = (counts[code] ?? 0) + 1;
    const id = r[0];
    switch (code) {
        case 1:
            specs[id] = settings(r);
            break;
        case 2:
            elements[id] = await make(id, specs[id]);
            break;
        case 3: {
            const label = `case ${id} step ${r[1]}`;
            const e = elements[id];
            const st = e.state(r.slice(2, 35), r.slice(35, 68));
            check(`${label} Fi`, st.forces, r.slice(68, 101), scale[id], TOLERANCE);
            const p = e.plasticState();
            p.branches.forEach(b => branches.add(b));
            check(`${label} state`, [...p.alpha, ...p.ccpInverse], r.slice(101, 181), 0, TOLERANCE);
            check(`${label} H`, e.krm(1, 0.5, 0), r.slice(181, 181 + N * N), 0, TOLERANCE);
            break;
        }
        case 9: {
            const e = elements[id];
            const before = e.plasticState();
            assert.throws(() => e.state(r.slice(2, 35), r.slice(35, 68)));
            assert.deepEqual(e.plasticState().alpha, before.alpha);
            break;
        }
        case 7:
            check(`case ${id} checkpoint`, elements[id].checkpoint(), r.slice(1), 0, TOLERANCE);
            break;
        case 8: {
            const fresh = await make(id, specs[id]);
            fresh.restore(elements[id].checkpoint());
            check(`case ${id} restored Fi`, fresh.state(r.slice(1, 34), r.slice(34, 67)).forces, r.slice(67, 100), scale[id], TOLERANCE);
            break;
        }
        default:
            assert.fail(`record ${code}`);
    }
}
assert.deepEqual([counts[1], counts[2], counts[3], counts[7], counts[8], counts[9]], [8, 8, 60, 7, 7, 1]);
assert.deepEqual([...branches].sort(), [0, 1, 2, 3, 4, 5]);
// Invalid settings are refused.
const e = await make(1, specs[1]);
assert.throws(() => e.formulation({ law: "j2", iterations: 0 }));
assert.throws(() => e.formulation({ law: "cap", friction: 30, cone: 2, capBeta: 1, iterations: 5, table: { x: [0], y: [1] } }));
assert.throws(() => e.restore(new Array(84).fill(0).map((_, i) => (i === 0 ? 7 : 0))));
console.log(`fea-ancf-3813-9-plastic: ${stats.compared} values, worst relative error ${stats.worst}`);
