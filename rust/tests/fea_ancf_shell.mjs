// ChMaterialShellANCF and ChElementShellANCF_3423 replayed through WebAssembly from the CSV files
// of fea_ancf_shell.rs. Tolerances match the native test: every record is compared as a whole,
// max|a - b| <= 1e-11 max(1, max|expected|, scale), where scale is the largest internal force (or
// stress) of the element over its states; the mesh solves use 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfShell } from "../web/chrono.mjs";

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
const spec = (kind, rho, e, nu, g) =>
    kind === 0 ? { type: "isotropic", density: rho, young: e[0], poisson: nu[0] } : { type: "orthotropic", density: rho, e, nu, g };
const maxAbs = (scale, values) => values.reduce((m, v) => Math.max(m, Math.abs(v)), scale);

async function replayMaterial() {
    const shell = await createAncfShell(wasm);
    const all = await rows("fea-ancf-shell-material.csv");
    assert.equal(all.length, 4);
    for (const r of all) {
        check("E_eps", shell.material(spec(r[1], r[2], r.slice(3, 6), r.slice(6, 9), r.slice(9, 12))), r.slice(12, 48), 0, TOLERANCE);
    }
}

async function replayElement() {
    const shell = await createAncfShell(wasm);
    const all = await rows("fea-ancf-shell-element.csv");
    const scale = {};
    const stressScale = {};
    for (const r of all) {
        if (r[0] === 3) scale[r[1]] = maxAbs(scale[r[1]] ?? 0, r.slice(51, 75));
        if (r[0] === 7) stressScale[r[1]] = maxAbs(stressScale[r[1]] ?? 0, r.slice(13, 19));
    }
    const layers = {};
    const reference = {};
    const elements = {};
    for (const r of all) {
        const id = r[1];
        switch (r[0]) {
            case 1:
                (layers[id] ??= []).push({ thickness: r[4], angle: r[5], material: spec(r[3], r[6], r.slice(7, 10), r.slice(10, 13), r.slice(13, 16)) });
                break;
            case 2: {
                reference[id] = r.slice(2, 26);
                const e = shell.element(r.slice(2, 26), { lengthX: r[26], lengthY: r[27], alpha: r[28], layers: layers[id] });
                const p = e.properties();
                check("properties", [p.density, p.thickness], r.slice(29, 31), 0, TOLERANCE);
                elements[id] = e;
                break;
            }
            case 3: {
                const label = `case ${id} state ${r[2]}`;
                const e = elements[id];
                const s = e.state(r.slice(3, 27), r.slice(27, 51));
                check(`${label} Fi`, s.forces, r.slice(51, 75), scale[id], TOLERANCE);
                check(`${label} K`, s.stiffness, r.slice(75, 651), 0, TOLERANCE);
                check(`${label} R`, s.damping, r.slice(651, 1227), 0, TOLERANCE);
                check(`${label} M`, s.mass, r.slice(1227, 1803), 0, TOLERANCE);
                check(`${label} alpha`, s.eas, r.slice(1803, 1803 + 5 * layers[id].length), 0, TOLERANCE);
                check(`${label} krm`, e.krm(2, 3, 5), r.slice(75, 651).map((k, i) => 2 * k + 3 * r[651 + i] + 5 * r[1227 + i]), 0, TOLERANCE);
                break;
            }
            case 7: {
                const d = elements[id].section(r[3], r.slice(4, 7));
                check(`case ${id} layer ${r[3]} strain`, d.strain, r.slice(7, 13), 0, TOLERANCE);
                check(`case ${id} layer ${r[3]} stress`, d.stress, r.slice(13, 19), stressScale[id], TOLERANCE);
                break;
            }
            case 8:
                check("gravity", elements[id].gravity(r.slice(2, 5)), r.slice(5, 29), 0, TOLERANCE);
                break;
            case 4: {
                const e = elements[id];
                const s = e.shape(r[2], r[3], r[4]);
                check("shape", [...s.n, ...s.nx, ...s.ny, ...s.nz], r.slice(5, 37), 0, TOLERANCE);
                check("detJ0", [s.detJ0], r.slice(37, 38), 0, TOLERANCE);
                check("normal", e.normal(r.slice(41, 65), r[2], r[3]), r.slice(38, 41), 0, TOLERANCE);
                break;
            }
            case 5: {
                const e = elements[id];
                const x = r.slice(61, 85);
                const surface = e.load(x, r[2], r[3], r.slice(5, 11));
                const volume = e.load(x, r[2], r[3], r.slice(5, 11), { w: r[4], volume: true });
                check("Qi surface", surface.generalizedForce, r.slice(11, 35), 0, TOLERANCE);
                check("detJ surface", [surface.jacobian], r.slice(35, 36), 0, TOLERANCE);
                check("Qi volume", volume.generalizedForce, r.slice(36, 60), 0, TOLERANCE);
                check("detJ volume", [volume.jacobian], r.slice(60, 61), 0, TOLERANCE);
                break;
            }
            default:
                assert.fail(`record ${r[0]}`);
        }
    }
    assert.equal(all.filter(r => r[0] === 7).length, 108);
}

async function replayMesh() {
    const all = await rows("fea-ancf-shell-mesh.csv");
    const layers = [
        { thickness: 0.01, angle: 0, material: spec(0, 1000, [2.0e7], [0.3]) },
        { thickness: 0.01, angle: 0.5, material: spec(1, 1500, [3.0e7, 1.0e7, 1.0e7], [0.3, 0.25, 0.2], [4.0e6, 3.0e6, 2.5e6]) },
    ];
    const build = async () => {
        const mesh = (await createAncfShell(wasm)).mesh([0, 0, -9.81]);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 8), force: r.slice(9, 12) }, r[8] === 1);
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement([r[2], r[3], r[4], r[5]], { lengthX: 0.5, lengthY: 0.3, alpha: 0.01, layers });
        return mesh;
    };
    const fixed = new Set(all.filter(r => r[0] === 10 && r[8] === 1).map(r => r[1]));
    let mesh = await build();
    mesh.solveStatic();
    const staticState = mesh.state();
    for (const r of all.filter(r => r[0] === 12)) check(`static node ${r[1]}`, staticState.nodes[r[1]].coordinates, r.slice(2, 8), 0, MESH_TOLERANCE);
    mesh = await build();
    staticState.nodes.forEach((_, i) => {
        if (!fixed.has(i)) mesh.setVelocity(i, [0, 0.05 * i, 0.1, 0.02 * i, 0.01, 0]);
    });
    const steps = all.filter(r => r[0] === 13);
    assert.equal(steps.length, 10);
    for (const r of steps) {
        mesh.step(0.002);
        const s = mesh.state();
        check("time", [s.time], r.slice(2, 3), 0, MESH_TOLERANCE);
        s.nodes.forEach((n, i) => check(`step ${r[1]} node ${i}`, [...n.coordinates, ...n.velocity], r.slice(3 + 12 * i, 15 + 12 * i), 0, MESH_TOLERANCE));
    }
}

async function rejections() {
    const shell = await createAncfShell(wasm);
    const iron = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3 };
    const x = Array.from({ length: 24 }, () => 0);
    [[0, 0], [0.5, 0], [0.5, 0.3], [0, 0.3]].forEach(([px, py], n) => { x[6 * n] = px; x[6 * n + 1] = py; x[6 * n + 5] = 1; });
    assert.throws(() => shell.material({ type: "isotropic", density: 1, young: 1e6, poisson: -1 }));
    assert.throws(() => shell.material({ type: "isotropic", density: 0, young: 1e6, poisson: 0.3 }));
    assert.throws(() => shell.element(x, { lengthX: 0, lengthY: 0.3, layers: [{ thickness: 0.01, material: iron }] }));
    assert.throws(() => shell.element(x, { lengthX: 0.5, lengthY: 0.3, layers: [{ thickness: -1, material: iron }] }));
    assert.throws(() => shell.element(x, { lengthX: 0.5, lengthY: 0.3, layers: [] }));
    const e = shell.element(x, { lengthX: 0.5, lengthY: 0.3, layers: [{ thickness: 0.01, material: iron }] });
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.throws(() => e.section(7, [0, 0, 0]));
    const f = e.state(x).forces;
    assert.ok(f.every(v => Math.abs(v) < 1e-6));
    assert.throws(() => shell.mesh().addNode({ coordinates: [0, 0, 0] }));
}

await replayMaterial();
await replayElement();
await replayMesh();
await rejections();
console.log(`fea_ancf_shell: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
