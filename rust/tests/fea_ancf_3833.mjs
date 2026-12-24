// ChElementShellANCF_3833 replayed through WebAssembly from the CSV files of fea_ancf_3833.rs, for both
// internal force methods. Tolerances match the native test: every record is compared as a whole,
// max|a - b| <= 1e-11 max(1, max|expected|, scale), where scale is the largest internal force of the
// case over its states; the mesh solves use 1e-8. The static solution of the mesh amplifies rounding of the
// Jacobian: the two internal force styles of Chrono differ by 1.1e-8 in the fixture, so the static comparison allows
// twice that measured difference when it is larger than 1e-8. The dynamic steps keep 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfShell3833 } from "../web/chrono.mjs";
import { check, rows, spec, stats } from "./common/replay.mjs";
import { METHODS, replayElements } from "./common/solid_replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const MESH_TOLERANCE = 1e-8;

async function replayElement() {
    const layerSpecs = records => records.map(r => ({ thickness: r[3], angle: r[4], material: spec(r[2], r[5], r.slice(6, 9), r.slice(9, 12), r.slice(12, 15)) }));
    const counts = await replayElements(new URL("fea-ancf-3833-element.csv", import.meta.url), {
        n: 72,
        densityIndex: 76,
        async build(method, h, records) {
            const api = await createAncfShell3833(wasm);
            return api.element(h.slice(0, 72), { alpha: h[74], offset: h[75], method, layers: layerSpecs(records) });
        },
    });
    assert.equal(counts[3], 60);
    assert.equal(counts[7], 27);
}

async function replayMesh() {
    const all = await rows(new URL("fea-ancf-3833-mesh.csv", import.meta.url));
    const layers = [
        { thickness: 0.01, angle: 0, material: spec(0, 1000, [2.0e7], [0.3]) },
        { thickness: 0.01, angle: 0.5, material: spec(1, 1500, [3.0e7, 1.0e7, 1.0e7], [0.3, 0.25, 0.2], [4.0e6, 3.0e6, 2.5e6]) },
    ];
    // Records 10: code, id, x[9], fixed, force[3]; 11: code, id, nodes[8].
    const fixed = new Set(all.filter(r => r[0] === 10 && r[11] === 1).map(r => r[1]));
    const build = async method => {
        const mesh = (await createAncfShell3833(wasm)).mesh([0, 0, -9.81]);
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 11), force: r.slice(12, 15) }, r[11] === 1);
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement(r.slice(2, 10), { alpha: 0.01, method, layers });
        return mesh;
    };
    // The sensitivity of the static solve: the difference of the two methods of Chrono in the fixture.
    const staticRows = all.filter(r => r[0] === 12);
    const gap = Math.max(...staticRows.filter(a => a[1] === 0).map(a => {
        const b = staticRows.find(b => b[1] === 1 && b[2] === a[2]);
        const top = Math.max(1, ...a.slice(3, 12).map(Math.abs));
        return Math.max(...a.slice(3, 12).map((v, k) => Math.abs(v - b[3 + k]))) / top;
    }));
    const staticTolerance = Math.max(MESH_TOLERANCE, 2 * gap);
    console.log(`static tolerance ${staticTolerance.toExponential(2)} (difference of the methods of Chrono ${gap.toExponential(2)})`);
    let statics = 0;
    for (const [m, method] of METHODS.entries()) {
        let mesh = await build(method);
        mesh.solveStatic();
        const staticState = mesh.state();
        for (const r of all.filter(r => r[0] === 12 && r[1] === m)) {
            check(`static method ${m} node ${r[2]}`, staticState.nodes[r[2]].coordinates, r.slice(3, 12), 0, staticTolerance);
            statics++;
        }
        mesh = await build(method);
        staticState.nodes.forEach((_, i) => {
            if (!fixed.has(i)) mesh.setVelocity(i, [0, 0.05 * i, 0.1, 0.02 * i, 0.01, 0, 0.01, 0, 0.02 * i]);
        });
        const steps = all.filter(r => r[0] === 13 && r[1] === m);
        assert.equal(steps.length, 10);
        for (const r of steps) {
            mesh.step(0.002);
            const s = mesh.state();
            check("time", [s.time], r.slice(3, 4), 0, MESH_TOLERANCE);
            s.nodes.forEach((n, i) => check(`method ${m} step ${r[2]} node ${i}`, [...n.coordinates, ...n.velocity], r.slice(4 + 18 * i, 22 + 18 * i), 0, MESH_TOLERANCE));
        }
    }
    assert.equal(statics, 26);
}

async function rejections() {
    const api = await createAncfShell3833(wasm);
    const iron = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3 };
    const x = Array.from({ length: 72 }, () => 0);
    const corners = [[0, 0], [0.5, 0], [0.5, 0.3], [0, 0.3]];
    const points = [...corners, ...corners.map((p, k) => [0.5 * (p[0] + corners[(k + 1) % 4][0]), 0.5 * (p[1] + corners[(k + 1) % 4][1])])];
    points.forEach(([px, py], n) => { x[9 * n] = px; x[9 * n + 1] = py; x[9 * n + 5] = 1; });
    const layers = [{ thickness: 0.01, material: iron }];
    assert.throws(() => api.element(x, { layers: [{ thickness: -1, material: iron }] }));
    assert.throws(() => api.element(x, { layers: [] }));
    assert.throws(() => api.element(x, { alpha: -1, layers }));
    assert.throws(() => api.element(x.slice(1), { layers }));
    const e = api.element(x, { layers });
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.throws(() => e.stress(x, x.map(() => 0), 7, [0, 0, 0]));
    assert.ok(e.state(x).forces.every(v => Math.abs(v) < 1e-6));
    assert.throws(() => api.mesh().addNode({ coordinates: [0, 0, 0] }));
    assert.throws(() => api.mesh().addElement([0, 1, 2], { layers }));
}

await replayElement();
await replayMesh();
await rejections();
console.log(`fea_ancf_3833: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
