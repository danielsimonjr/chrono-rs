// ChElementHexaANCF_3813 replayed through WebAssembly from the CSV files of fea_ancf_3813.rs. Tolerances match the
// native test: every record is compared as a whole, max|a - b| <= tol max(1, max|expected|, scale), with the scale of
// the internal forces the largest internal force of the case over its states. The linear elastic cases use 1e-11. The
// Mooney-Rivlin tangent of Chrono is a forward difference with the step 1e-6, so the matrices of those cases and the
// internal force after the iteration that uses them use 1e-9 (about ten rounding units divided by the step). The mesh
// solves use 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfHexa3813 } from "../web/chrono.mjs";
import { check, matVec, maxAbs, probe, rows, stats } from "./common/replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const TOLERANCE_RUBBER = 1e-9;
const MESH_TOLERANCE = 1e-8;

// A record 1: case, law, E, nu, rho, beta, c1, c2.
const specOf = ([c, law, young, poisson, density, beta, c1, c2], lengths) => ({
    ...lengths,
    young, poisson, density, beta,
    law: law === 0 ? { type: "linear" } : { type: "mooneyRivlin", c1, c2 },
});

async function replayElement() {
    const all = (await rows(new URL("fea-ancf-3813-element.csv", import.meta.url))).map(([code, ...r]) => ({ code, r }));
    const scale = {};
    for (const { code, r } of all) if (code === 3) scale[r[0]] = maxAbs(scale[r[0]] ?? 0, r.slice(26, 50));
    const specs = {};
    const elements = {};
    const counts = {};
    const w = probe(24);
    for (const { code, r } of all) {
        counts[code] = (counts[code] ?? 0) + 1;
        const id = r[0];
        const tol = specs[id]?.law?.type === "mooneyRivlin" ? TOLERANCE_RUBBER : TOLERANCE;
        switch (code) {
            case 1:
                specs[id] = r;
                break;
            case 2: {
                const api = await createAncfHexa3813(wasm);
                const e = api.element(r.slice(1, 25), specOf(specs[id], { lengthX: r[25], lengthY: r[26], lengthZ: r[27] }));
                specs[id] = specOf(specs[id], {});
                check("density", [e.properties().density], [r[28]], 0, TOLERANCE);
                elements[id] = e;
                break;
            }
            case 10:
                check(`case ${id} M`, elements[id].krm(0, 0, 1), r.slice(1), 0, TOLERANCE);
                assert.throws(() => elements[id].krm(1, 0, 0));
                break;
            case 8:
                check(`case ${id} gravity`, elements[id].gravity(r.slice(1, 4)), r.slice(4, 28), 0, TOLERANCE);
                break;
            case 3: {
                const label = `case ${id} state ${r[1]}`;
                const st = elements[id].state(r.slice(2, 26));
                check(`${label} Fi`, st.forces, r.slice(26, 50), scale[id], tol);
                check(`${label} K`, st.stiffness, r.slice(50, 626), 0, tol);
                check(`${label} R`, st.damping, r.slice(626, 1202), 0, tol);
                check(`${label} alpha`, st.eas, r.slice(1202, 1211), 0, tol);
                check(`${label} Kw`, matVec(st.stiffness, w), matVec(r.slice(50, 626), w), 0, tol);
                const want = r.slice(50, 626).map((k, i) => 0.7 * k + 1.3 * r[626 + i]);
                check(`${label} krm`, elements[id].krm(0.7, 1.3, 0), want, 0, tol);
                assert.deepEqual(elements[id].properties().eas, st.eas);
                break;
            }
            case 13: {
                const q = elements[id].load(r.slice(1, 4), r.slice(4, 10));
                check(`case ${id} NF`, q.generalizedForce, r.slice(10, 34), 0, TOLERANCE);
                check(`case ${id} detJ`, [q.jacobian], [r[34]], 0, TOLERANCE);
                break;
            }
            case 4: {
                const s = elements[id].shape(r.slice(1, 4));
                check(`case ${id} shape`, [...s.n, ...s.nx, ...s.ny, ...s.nz], r.slice(4, 36), 0, TOLERANCE);
                break;
            }
            default:
                assert.fail(`record ${code}`);
        }
    }
    assert.deepEqual([counts[1], counts[2], counts[3], counts[4], counts[8], counts[10], counts[13]], [4, 4, 24, 20, 4, 4, 20]);
}

async function replayMesh() {
    const all = await rows(new URL("fea-ancf-3813-mesh.csv", import.meta.url));
    const spec = law => specOf(law === 0 ? [0, 0, 3.0e7, 0.3, 1500, 0.002, 0, 0] : [0, 1, 1.0e7, 0.3, 1100, 0.002, 5.5e5, 1.4e5], { lengthX: 0.25, lengthY: 0.3, lengthZ: 0.2 });
    // Records 10: code, id, x[3], fixed, force[3]; 11: code, id, nodes[8].
    const build = async law => {
        const mesh = (await createAncfHexa3813(wasm)).mesh([0, 0, -9.81]);
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 5), force: r.slice(6, 9) }, r[5] === 1);
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement(r.slice(2, 10), spec(law));
        return mesh;
    };
    const free = all.filter(r => r[0] === 10 && r[5] === 0).map(r => r[1]);
    let statics = 0;
    let steps = 0;
    for (const law of [0, 1]) {
        let mesh = await build(law);
        mesh.solveStatic();
        const state = mesh.state();
        for (const r of all.filter(r => r[0] === 12 && r[1] === law)) {
            check(`static law ${law} node ${r[2]}`, state.nodes[r[2]].coordinates, r.slice(3, 6), 0, MESH_TOLERANCE);
            statics++;
        }
        mesh = await build(law);
        for (const i of free) mesh.setVelocity(i, [0, 0.05 * i, 0.1]);
        for (const r of all.filter(r => r[0] === 13 && r[1] === law)) {
            mesh.step(0.002);
            const s = mesh.state();
            check("time", [s.time], r.slice(3, 4), 0, MESH_TOLERANCE);
            s.nodes.forEach((n, i) => check(`law ${law} step ${r[2]} node ${i}`, [...n.coordinates, ...n.velocity], r.slice(4 + 6 * i, 10 + 6 * i), 0, MESH_TOLERANCE));
            steps++;
        }
    }
    assert.equal(statics, 24);
    assert.equal(steps, 20);
}

async function rejections() {
    const api = await createAncfHexa3813(wasm);
    const x = [[0, 0, 0], [0.4, 0, 0], [0.4, 0.2, 0], [0, 0.2, 0], [0, 0, 0.1], [0.4, 0, 0.1], [0.4, 0.2, 0.1], [0, 0.2, 0.1]].flat();
    const spec = { lengthX: 0.4, lengthY: 0.2, lengthZ: 0.1, young: 1e7, poisson: 0.3, density: 1000, law: { type: "mooneyRivlin", c1: 5.5e5, c2: 1.4e5 } };
    assert.throws(() => api.element(x, { ...spec, young: -1 }));
    assert.throws(() => api.element(x, { ...spec, poisson: 0.5 }));
    assert.throws(() => api.element(x, { ...spec, lengthX: 0 }));
    assert.throws(() => api.element(x, { ...spec, law: { type: "other" } }));
    assert.throws(() => api.element(x.slice(1), spec));
    const e = api.element(x, spec);
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.throws(() => e.setEas(new Array(9).fill(NaN)));
    // A flat element has a singular Mooney-Rivlin state: Chrono loops for ever, the port reports an error.
    assert.throws(() => e.state(x.map((v, i) => (i % 3 === 2 ? 0 : v))));
    assert.ok(e.state(x).forces.every(v => Math.abs(v) < 1e-3));
    assert.throws(() => api.mesh().addNode({ coordinates: [0, 0] }));
    assert.throws(() => api.mesh().addElement([0, 1, 2], spec));
}

await replayElement();
await replayMesh();
await rejections();
console.log(`fea_ancf_3813: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
