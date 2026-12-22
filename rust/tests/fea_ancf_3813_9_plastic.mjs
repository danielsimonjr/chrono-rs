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
const branches = {};  // per law: 0 elastic Hencky, 1 J2, 2 Drucker-Prager, 3 cap
const lawOf = {};
for (const { code, r } of all) {
    counts[code] = (counts[code] ?? 0) + 1;
    const id = r[0];
    switch (code) {
        case 1:
            lawOf[id] = r[1];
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
            p.branches.forEach(b => (branches[lawOf[id]] ??= new Set()).add(b));
            check(`${label} state`, [...p.alpha, ...p.ccpInverse], r.slice(101, 181), 0, TOLERANCE);
            check(`${label} H`, e.krm(1, 0.5, 0), r.slice(181, 181 + N * N), 0, TOLERANCE);
            break;
        }
        case 6:
            // The table has no Wasm call of its own; it acts through the cap returns of the same case.
            break;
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
assert.deepEqual([counts[1], counts[2], counts[3], counts[6], counts[7], counts[8], counts[9]], [11, 11, 73, 21, 10, 10, 1]);
const sorted = law => [...branches[law]].sort((a, b) => a - b);
assert.deepEqual([sorted(0), sorted(1), sorted(2), sorted(3)], [[0], [0, 1], [0, 2, 3], [0, 2, 3, 4, 5]]);
// Invalid settings are refused.
const e = await make(1, specs[1]);
assert.throws(() => e.formulation({ law: "j2", iterations: 0 }));
assert.throws(() => e.formulation({ law: "j2", iterations: 2 ** 32 - 1 }));
assert.throws(() => e.formulation({ law: "cap", friction: 30, cone: 2, capBeta: 1, iterations: 5, table: { x: [0], y: [1] } }));
assert.throws(() => e.restore(new Array(84).fill(0).map((_, i) => (i === 0 ? 7 : 0))));
// A mesh element takes the formulation: at the stress-free box the Hencky and Green-Lagrange tangents agree, so one
// linear static step of a clamped brick gives the same displacements (to rounding, 1e-9 relative).
async function meshTip(formulation) {
    const api = await createAncfHexa3813x9(wasm);
    const mesh = api.mesh([0, 0, -9.81]);
    const x0 = geometry[1].x0;
    const ids = [];
    for (let n = 0; n < 8; n++) ids.push(mesh.addNode({ coordinates: x0.slice(3 * n, 3 * n + 3) }, [0, 3, 4, 7].includes(n)));
    ids.push(mesh.addNode({ coordinates: x0.slice(24, 33) }));
    mesh.addElement(ids, { lengthX: 0.2, lengthY: 0.2, lengthZ: 0.2, young: 2e8, poisson: 0.3, density: 7800 }, formulation);
    mesh.solveStatic();
    return mesh.state().nodes.flatMap(n => Array.from(n.coordinates));
}
const greenLagrange = await meshTip();
check("mesh Hencky against Green-Lagrange", await meshTip({ strain: "hencky", law: "j2", yieldStress: 4e5 }), greenLagrange, 0, 1e-9);
// A cap table whose length doubled overflows the address space is refused, not a trap of the instance.
{
    const raw = (await WebAssembly.instantiate(await WebAssembly.compile(wasm))).exports;
    const values = Float64Array.from([4, 1e5, 1e6, 5, 1e-8, 30, 20, 2, 1.2, 2 ** 31]);
    const at = raw.input_buffer(values.byteLength) >>> 0;
    new Uint8Array(raw.memory.buffer, at, values.byteLength).set(new Uint8Array(values.buffer));
    assert.notEqual(raw.ancf_hexa9_formulation(), 0);
}
// A mesh step that fails after the forces were evaluated leaves the plastic state unchanged: the next steps match those of a
// mesh that never tried the failed step. Drucker-Prager is used because its return from a returned state is not idempotent.
async function shearedBlock(tryFailedStep) {
    const api = await createAncfHexa3813x9(wasm);
    const mesh = api.mesh([0, 0, 0]);
    const x0 = geometry[3].x0;
    const ids = [];
    for (let n = 0; n < 8; n++) {
        const fixed = [0, 3, 4, 7].includes(n);
        ids.push(mesh.addNode({ coordinates: x0.slice(3 * n, 3 * n + 3), velocity: fixed ? [0, 0, 0] : [0, 0, 0.5] }, fixed));
    }
    ids.push(mesh.addNode({ coordinates: x0.slice(24, 33) }));
    mesh.addElement(ids, { lengthX: 0.2, lengthY: 0.2, lengthZ: 0.2, young: 1e8, poisson: 0.3, density: 2000 },
                    { law: "druckerPrager", yieldStress: 2e4, hardeningSlope: 1e6, iterations: 30, tolerance: 1e-6, friction: 30, dilatancy: 10, cone: 1 });
    for (let i = 0; i < 3; i++) mesh.step(1e-3);
    if (tryFailedStep) assert.throws(() => mesh.step(1e300));
    for (let i = 0; i < 3; i++) mesh.step(1e-3);
    return mesh.state().nodes.flatMap(n => [...n.coordinates, ...n.velocity]);
}
assert.deepEqual(await shearedBlock(true), await shearedBlock(false));
console.log(`fea-ancf-3813-9-plastic: ${stats.compared} values, worst relative error ${stats.worst}`);
