// ChMaterialShellReissner and ChElementShellReissner4 replayed through WebAssembly from the
// CSV files of fea_reissner.rs. Tolerances match the native test: every record is compared as a
// whole, max|a - b| <= 1e-11 max(1, max|expected|, scale), where scale is the largest internal
// force of the element over its states; the mesh solves use 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createReissnerShell } from "../web/chrono.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const MESH_TOLERANCE = 1e-8;
const stats = { compared: 0, worst: 0 };

async function rows(name) {
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    return text.trim().split("\n").map(line => line.split(",").map(Number));
}
function check(label, actual, expected, scale, tolerance) {
    actual = Array.from(actual);
    assert.equal(actual.length, expected.length, `${label} length`);
    const reach = expected.reduce((m, v) => Math.max(m, Math.abs(v)), Math.max(1, scale));
    const error = actual.reduce((m, a, i) => Math.max(m, Math.abs(a - expected[i])), 0) / reach;
    stats.compared += expected.length;
    stats.worst = Math.max(stats.worst, error);
    assert.ok(error <= tolerance, `${label}: relative error ${error}`);
}
const genericMatrix = Array.from({ length: 144 }, (_, k) => {
    const [i, j] = [Math.floor(k / 12), k % 12];
    return i === j ? 4.0e5 * (1 + 0.1 * i) : 1.0e3 / (1 + i + j);
});
function material(kind, p, density, damping) {
    const common = { density, damping, shearFactor: p[6], torqueFactor: p[7] };
    if (kind === 0) return { type: "isotropic", young: p[0], poisson: p[2], ...common };
    if (kind === 1) return { type: "orthotropic", ex: p[0], ey: p[1], nuXY: p[2], gXY: p[3], gXZ: p[4], gYZ: p[5], ...common };
    if (kind === 2) return { type: "orthotropicIsotropic", young: p[0], poisson: p[2], ...common };
    return { type: "generic", matrix: genericMatrix, density, damping };
}
const nodes = (x, q, v, w) =>
    Array.from({ length: 4 }, (_, i) => ({
        position: x.slice(3 * i, 3 * i + 3),
        rotation: q.slice(4 * i, 4 * i + 4),
        velocity: v.slice(3 * i, 3 * i + 3),
        angularVelocity: w.slice(3 * i, 3 * i + 3),
    }));

async function replayMaterial() {
    const shell = await createReissnerShell(wasm);
    let count = 0;
    for (const row of await rows("fea-reissner-material.csv")) {
        assert.equal(row.length, 351);
        const spec = material(row[1], row.slice(2, 10), row[10], row[11]);
        const d = shell.material(spec, { zInf: row[12], zSup: row[13], angle: row[14], strain: row.slice(15, 27), rate: row.slice(183, 195) });
        check("stress", d.stress, row.slice(27, 39), 0, TOLERANCE);
        check("C", d.stiffness, row.slice(39, 183), 0, TOLERANCE);
        check("damping stress", d.dampingStress, row.slice(195, 207), 0, TOLERANCE);
        check("R", d.dampingMatrix, row.slice(207, 351), 0, TOLERANCE);
        count += 1;
    }
    assert.equal(count, 24);
}

async function replayElement() {
    const shell = await createReissnerShell(wasm);
    const all = await rows("fea-reissner-element.csv");
    const counts = new Array(6).fill(0);
    let layers = [];
    let element, scale, state2;
    all.forEach((row, at) => {
        const code = row[0];
        counts[code] += 1;
        if (code === 1) {
            if (row[2] === 0) layers = [];
            layers.push({ thickness: row[3], angle: row[4], material: material(row[5], row.slice(6, 14), row[14], row[15]) });
        } else if (code === 2) {
            const reference = nodes(row.slice(3, 15), row.slice(15, 31), new Array(12).fill(0), new Array(12).fill(0));
            element = shell.element(reference, layers, row[2] < 1e8 ? { zBottom: row[2] } : {});
            const p = element.properties();
            check("properties", [p.thickness, p.density, p.lengthX, p.lengthY], row.slice(31, 35), 0, TOLERANCE);
            scale = 0;
            for (const r of all.slice(at + 1)) {
                if (r[0] === 1 || r[0] === 2) break;
                if (r[0] === 3) scale = Math.max(scale, ...r.slice(55, 79).map(Math.abs));
            }
        } else if (code === 3) {
            const state = nodes(row.slice(3, 15), row.slice(15, 31), row.slice(31, 43), row.slice(43, 55));
            const label = `case ${row[1]} state ${row[2]}`;
            const d = element.state(state);
            check(`${label} Fi`, d.forces, row.slice(55, 79), scale, TOLERANCE);
            check(`${label} K`, d.stiffness, row.slice(79, 655), scale, TOLERANCE);
            check(`${label} R`, d.damping, row.slice(655, 1231), scale, TOLERANCE);
            check(`${label} M`, d.mass, row.slice(1231, 1807), 0, TOLERANCE);
            const expected = Array.from({ length: 576 }, (_, i) => 0.7 * row[79 + i] + 0.3 * row[655 + i] + 1.9 * row[1231 + i]);
            check(`${label} KRM`, element.krm(0.7, 0.3, 1.9), expected, scale, TOLERANCE);
            if (row[2] === 2) state2 = state;
        } else if (code === 4) {
            // The normal of the generator belongs to state 2, which the element holds after its last state call.
            element.state(state2);
            const s = element.shape(row[2], row[3]);
            check("N", s.functions, row.slice(4, 8), 0, TOLERANCE);
            check("Nx", s.derivativeX, row.slice(8, 12), 0, TOLERANCE);
            check("Ny", s.derivativeY, row.slice(12, 16), 0, TOLERANCE);
            check("normal", s.normal, row.slice(16, 19), 0, TOLERANCE);
        } else if (code === 5) {
            const l = element.load(row[2], row[3], row.slice(5, 11));
            check("Qi", l.surface.loads, row.slice(11, 35), 0, TOLERANCE);
            check("detJ", [l.surface.determinant], [row[35]], 0, TOLERANCE);
            check("Qi volume", l.volume.loads, row.slice(36, 60), 0, TOLERANCE);
            check("detJ volume", [l.volume.determinant], [row[60]], 0, TOLERANCE);
        }
    });
    assert.deepEqual(counts, [0, 6, 4, 24, 16, 16]);
}

async function replayMesh() {
    const all = await rows("fea-reissner-mesh.csv");
    const layers = [
        { thickness: 0.01, angle: 0, material: material(0, [2.0e7, 0, 0.3, 0, 0, 0, 1, 0.1], 1000, 0.004) },
        { thickness: 0.01, angle: 0.5, material: material(1, [3.0e7, 1.0e7, 0.3, 4.0e6, 3.0e6, 2.5e6, 0.85, 0.1], 1500, 0.004) },
    ];
    const build = shell => {
        const mesh = shell.mesh();
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) {
            const id = mesh.addNode({ position: r.slice(2, 5), rotation: r.slice(5, 9) }, r[9] === 1);
            mesh.setLoad(id, r.slice(10, 13), r.slice(13, 16));
        }
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement(r.slice(2, 6), layers);
        return mesh;
    };
    const flatten = n => [...n.position, ...n.rotation, ...n.velocity, ...n.angularVelocity];
    let mesh = build(await createReissnerShell(wasm));
    mesh.solveStatic();
    const statics = all.filter(r => r[0] === 12);
    statics.forEach(r => check(`static node ${r[1]}`, flatten(mesh.state().nodes[r[1]]), r.slice(2, 15), 0, MESH_TOLERANCE));
    mesh = build(await createReissnerShell(wasm));
    for (const r of all.filter(r => r[0] === 10 && r[9] === 0)) mesh.setVelocity(r[1], [0, 0.05 * r[1], 0.1], [0.02 * r[1], 0.01, 0]);
    const steps = all.filter(r => r[0] === 13);
    for (const r of steps) {
        mesh.step(0.005);
        const s = mesh.state();
        check("time", [s.time], [r[2]], 0, TOLERANCE);
        s.nodes.forEach((n, id) => check(`step ${r[1]} node ${id}`, flatten(n), r.slice(3 + 13 * id, 16 + 13 * id), 0, MESH_TOLERANCE));
    }
    assert.equal(steps.length, 10);
    assert.equal(statics.length, 6);
}

async function rejections() {
    const shell = await createReissnerShell(wasm);
    const q = [1, 0, 0, 0];
    const reference = [[1, 1], [0, 1], [0, 0], [1, 0]].map(([x, y]) => ({ position: [x, y, 0], rotation: q }));
    const layer = { thickness: 0.02, material: { type: "isotropic", young: 2.1e7, poisson: 0.3, density: 900 } };
    assert.throws(() => shell.element(reference, []));
    assert.throws(() => shell.element(reference, [{ ...layer, thickness: 0 }]));
    assert.throws(() => shell.element(reference, [{ ...layer, material: { ...layer.material, young: -1 } }]));
    assert.throws(() => shell.element(reference, [{ ...layer, material: { ...layer.material, poisson: 1 } }]));
    assert.throws(() => shell.element([{ position: [NaN, 0, 0], rotation: q }, ...reference.slice(1)], [layer]));
    assert.throws(() => shell.element([{ position: [1, 1, 0], rotation: [2, 0, 0, 0] }, ...reference.slice(1)], [layer]));
    const element = shell.element(reference, [layer]);
    const state = reference.map(n => ({ ...n, velocity: [0, 0, 0], angularVelocity: [0, 0, 0] }));
    const good = element.state(state);
    const mass = [0, 1, 2, 3].reduce((m, n) => m + good.mass[(6 * n) * 24 + 6 * n], 0);
    assert.ok(Math.abs(mass - 0.02 * 900 * 1) < 1e-9, "unit square: mass = rho t A");
    assert.throws(() => element.state([{ ...state[0], position: [NaN, 0, 0] }, ...state.slice(1)]));
    assert.equal(element.krm(1, 0, 0).length, 576, "the previous state stays after a refused one");
    assert.throws(() => element.krm(NaN, 0, 0));
    const mesh = shell.mesh();
    mesh.setCompiledQuirks(true);
    assert.throws(() => mesh.addNode({ position: [NaN, 0, 0], rotation: q }));
    const id = mesh.addNode({ position: [0, 0, 0], rotation: q }, true);
    assert.throws(() => mesh.setLoad(9, [0, 0, 0]));
    assert.throws(() => mesh.addElement([id, id, id, id], [layer]));
    assert.throws(() => mesh.solveStatic());
    assert.throws(() => mesh.step(0));
}

await replayMaterial();
await replayElement();
await replayMesh();
await rejections();
console.log(`fea_reissner: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
