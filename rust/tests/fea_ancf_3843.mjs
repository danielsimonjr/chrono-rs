// ChElementHexaANCF_3843 replayed through WebAssembly from the CSV files of fea_ancf_3843.rs, for both
// internal force methods. Tolerances match the native test: every record is compared as a whole,
// max|a - b| <= 1e-11 max(1, max|expected|, scale), where scale is the largest internal force of the
// case over its states; the mesh solves use 1e-8. The static solution of the mesh may amplify rounding of
// the Jacobian: the static comparison allows twice the difference of Chrono's two internal force styles
// in the fixture when that is larger than 1e-8. The dynamic steps keep 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfHexa3843 } from "../web/chrono.mjs";
import { check, rows, spec, stats } from "./common/replay.mjs";
import { METHODS, replayElements } from "./common/solid_replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const MESH_TOLERANCE = 1e-8;

async function replayElement() {
    // Record 1: case, layer, kind, rho, E[3], nu[3], G[3].
    const materialOf = ([r]) => spec(r[2], r[3], r.slice(4, 7), r.slice(7, 10), r.slice(10, 13));
    const counts = await replayElements(new URL("fea-ancf-3843-element.csv", import.meta.url), {
        n: 96,
        densityIndex: 100,
        async build(method, h, records) {
            const api = await createAncfHexa3843(wasm);
            return api.element(h.slice(0, 96), { lengthX: h[96], lengthY: h[97], lengthZ: h[98], alpha: h[99], method, material: materialOf(records) });
        },
    });
    assert.equal(counts[3], 48);
    assert.equal(counts[13], 20);
    assert.equal(counts[14], 20);
}

async function replayMesh() {
    const all = await rows(new URL("fea-ancf-3843-mesh.csv", import.meta.url));
    const material = spec(1, 1500, [3.0e7, 1.0e7, 1.0e7], [0.3, 0.25, 0.2], [4.0e6, 3.0e6, 2.5e6]);
    // Records 10: code, id, x[12], fixed, force[3]; 11: code, id, nodes[8].
    const fixed = new Set(all.filter(r => r[0] === 10 && r[14] === 1).map(r => r[1]));
    const build = async method => {
        const mesh = (await createAncfHexa3843(wasm)).mesh([0, 0, -9.81]);
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 14), force: r.slice(15, 18) }, r[14] === 1);
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement(r.slice(2, 10), { lengthX: 0.25, lengthY: 0.3, lengthZ: 0.2, alpha: 0.01, method, material });
        return mesh;
    };
    // The sensitivity of the static solve: the difference of the two methods of Chrono in the fixture.
    const staticRows = all.filter(r => r[0] === 12);
    const gap = Math.max(...staticRows.filter(a => a[1] === 0).map(a => {
        const b = staticRows.find(b => b[1] === 1 && b[2] === a[2]);
        const top = Math.max(1, ...a.slice(3, 15).map(Math.abs));
        return Math.max(...a.slice(3, 15).map((v, k) => Math.abs(v - b[3 + k]))) / top;
    }));
    const staticTolerance = Math.max(MESH_TOLERANCE, 2 * gap);
    console.log(`static tolerance ${staticTolerance.toExponential(2)} (difference of the methods of Chrono ${gap.toExponential(2)})`);
    let statics = 0;
    for (const [m, method] of METHODS.entries()) {
        let mesh = await build(method);
        mesh.solveStatic();
        const staticState = mesh.state();
        for (const r of all.filter(r => r[0] === 12 && r[1] === m)) {
            check(`static method ${m} node ${r[2]}`, staticState.nodes[r[2]].coordinates, r.slice(3, 15), 0, staticTolerance);
            statics++;
        }
        mesh = await build(method);
        staticState.nodes.forEach((_, i) => {
            if (!fixed.has(i)) mesh.setVelocity(i, [0, 0.05 * i, 0.1, 0.02 * i, 0.01, 0, 0.01, 0, 0.02 * i, 0, 0.02, 0.01 * i]);
        });
        const steps = all.filter(r => r[0] === 13 && r[1] === m);
        assert.equal(steps.length, 10);
        for (const r of steps) {
            mesh.step(0.002);
            const s = mesh.state();
            check("time", [s.time], r.slice(3, 4), 0, MESH_TOLERANCE);
            s.nodes.forEach((n, i) => check(`method ${m} step ${r[2]} node ${i}`, [...n.coordinates, ...n.velocity], r.slice(4 + 24 * i, 28 + 24 * i), 0, MESH_TOLERANCE));
        }
    }
    assert.equal(statics, 24);
}

async function rejections() {
    const api = await createAncfHexa3843(wasm);
    const iron = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3 };
    const corners = [[0, 0, 0], [0.5, 0, 0], [0.5, 0.3, 0], [0, 0.3, 0], [0, 0, 0.2], [0.5, 0, 0.2], [0.5, 0.3, 0.2], [0, 0.3, 0.2]];
    const x = Array.from({ length: 96 }, () => 0);
    corners.forEach((p, n) => { x.splice(12 * n, 3, ...p); x[12 * n + 3] = 1; x[12 * n + 7] = 1; x[12 * n + 11] = 1; });
    const dims = { lengthX: 0.5, lengthY: 0.3, lengthZ: 0.2 };
    assert.throws(() => api.element(x, { ...dims, material: { ...iron, young: -1 } }));
    assert.throws(() => api.element(x, { ...dims, material: undefined }));
    assert.throws(() => api.element(x, { ...dims, alpha: -1, material: iron }));
    assert.throws(() => api.element(x, { ...dims, lengthX: 0, material: iron }));
    assert.throws(() => api.element(x.slice(1), { ...dims, material: iron }));
    const e = api.element(x, { ...dims, material: iron });
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.throws(() => e.stress(x, x.map(() => 0), 7, [0, 0, 0]));
    assert.ok(e.state(x).forces.every(v => Math.abs(v) < 1e-3));
    assert.throws(() => api.mesh().addNode({ coordinates: [0, 0, 0] }));
    assert.throws(() => api.mesh().addElement([0, 1, 2], { ...dims, material: iron }));
}

await replayElement();
await replayMesh();
await rejections();
console.log(`fea_ancf_3843: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
