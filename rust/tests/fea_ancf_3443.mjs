// ChElementShellANCF_3443 replayed through WebAssembly from the CSV files of fea_ancf_3443.rs, for both
// internal force methods. Tolerances match the native test: every record is compared as a whole,
// max|a - b| <= 1e-11 max(1, max|expected|, scale), where scale is the largest internal force of the
// case over its states; the mesh solves use 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfShell3443 } from "../web/chrono.mjs";
import { check, rows, spec, stats } from "./common/replay.mjs";
import { METHODS, replayElements } from "./common/solid_replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const MESH_TOLERANCE = 1e-8;

async function replayElement() {
    const layerSpecs = records => records.map(r => ({ thickness: r[3], angle: r[4], material: spec(r[2], r[5], r.slice(6, 9), r.slice(9, 12), r.slice(12, 15)) }));
    const counts = await replayElements(new URL("fea-ancf-3443-element.csv", import.meta.url), {
        n: 48,
        densityIndex: 52,
        async build(method, h, records) {
            const api = await createAncfShell3443(wasm);
            return api.element(h.slice(0, 48), { lengthX: h[48], lengthY: h[49], alpha: h[50], offset: h[51], method, layers: layerSpecs(records) });
        },
    });
    assert.equal(counts[3], 60);
    assert.equal(counts[7], 27);
}

async function replayMesh() {
    const all = await rows(new URL("fea-ancf-3443-mesh.csv", import.meta.url));
    const layers = [
        { thickness: 0.01, angle: 0, material: spec(0, 1000, [2.0e7], [0.3]) },
        { thickness: 0.01, angle: 0.5, material: spec(1, 1500, [3.0e7, 1.0e7, 1.0e7], [0.3, 0.25, 0.2], [4.0e6, 3.0e6, 2.5e6]) },
    ];
    const fixed = new Set(all.filter(r => r[0] === 10 && r[14] === 1).map(r => r[1]));
    const build = async method => {
        const mesh = (await createAncfShell3443(wasm)).mesh([0, 0, -9.81]);
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 14), force: r.slice(15, 18) }, r[14] === 1);
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement([r[2], r[3], r[4], r[5]], { lengthX: 0.5, lengthY: 0.3, alpha: 0.01, method, layers });
        return mesh;
    };
    let statics = 0;
    for (const [m, method] of METHODS.entries()) {
        let mesh = await build(method);
        mesh.solveStatic();
        const staticState = mesh.state();
        for (const r of all.filter(r => r[0] === 12 && r[1] === m)) {
            check(`static method ${m} node ${r[2]}`, staticState.nodes[r[2]].coordinates, r.slice(3, 15), 0, MESH_TOLERANCE);
            statics++;
        }
        mesh = await build(method);
        staticState.nodes.forEach((_, i) => {
            if (!fixed.has(i)) mesh.setVelocity(i, [0, 0.05 * i, 0.1, 0.02 * i, 0.01, 0, 0, 0, 0, 0.01, 0, 0.02 * i]);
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
    assert.equal(statics, 12);
}

async function rejections() {
    const api = await createAncfShell3443(wasm);
    const iron = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3 };
    const x = Array.from({ length: 48 }, () => 0);
    [[0, 0], [0.5, 0], [0.5, 0.3], [0, 0.3]].forEach(([px, py], n) => { x[12 * n] = px; x[12 * n + 1] = py; x[12 * n + 3] = 1; x[12 * n + 7] = 1; x[12 * n + 11] = 1; });
    const layers = [{ thickness: 0.01, material: iron }];
    assert.throws(() => api.element(x, { lengthX: 0, lengthY: 0.3, layers }));
    assert.throws(() => api.element(x, { lengthX: 0.5, lengthY: 0.3, layers: [{ thickness: -1, material: iron }] }));
    assert.throws(() => api.element(x, { lengthX: 0.5, lengthY: 0.3, layers: [] }));
    assert.throws(() => api.element(x, { lengthX: 0.5, lengthY: 0.3, alpha: -1, layers }));
    assert.throws(() => api.element(x.slice(1), { lengthX: 0.5, lengthY: 0.3, layers }));
    const e = api.element(x, { lengthX: 0.5, lengthY: 0.3, layers });
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.throws(() => e.stress(x, x.map(() => 0), 7, [0, 0, 0]));
    assert.ok(e.state(x).forces.every(v => Math.abs(v) < 1e-6));
    assert.throws(() => api.mesh().addNode({ coordinates: [0, 0, 0] }));
    assert.throws(() => api.mesh().addElement([0, 1, 2], { lengthX: 0.5, lengthY: 0.3, layers }));
}

await replayElement();
await replayMesh();
await rejections();
console.log(`fea_ancf_3443: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
