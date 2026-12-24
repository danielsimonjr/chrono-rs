// ChElementHexaANCF_3813_9 (Green-Lagrange strain formulation) replayed through WebAssembly from the CSV files of
// fea_ancf_3813_9.rs. Tolerances match the native test: every record is compared as a whole,
// max|a - b| <= 1e-11 max(1, max|expected|, scale), with the scale of the internal forces the largest internal force of
// the case over its states; the mesh solves use 1e-8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfHexa3813x9 } from "../web/chrono.mjs";
import { check, maxAbs, rows, stats } from "./common/replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const MESH_TOLERANCE = 1e-8;

async function replayElement() {
    const all = (await rows(new URL("fea-ancf-3813-9-element.csv", import.meta.url))).map(([code, ...r]) => ({ code, r }));
    const scale = {};
    for (const { code, r } of all) if (code === 3) scale[r[0]] = maxAbs(scale[r[0]] ?? 0, r.slice(68, 101));
    const specs = {};
    const elements = {};
    const counts = {};
    for (const { code, r } of all) {
        counts[code] = (counts[code] ?? 0) + 1;
        const id = r[0];
        switch (code) {
            case 1:
                specs[id] = { young: r[1], poisson: r[2], density: r[3], alpha: r[4] };
                break;
            case 2: {
                const api = await createAncfHexa3813x9(wasm);
                const e = api.element(r.slice(1, 34), { ...specs[id], lengthX: r[34], lengthY: r[35], lengthZ: r[36] });
                check("density", [e.properties().density], [r[37]], 0, TOLERANCE);
                elements[id] = e;
                break;
            }
            case 10:
                check(`case ${id} M`, elements[id].krm(0, 0, 1), r.slice(1), 0, TOLERANCE);
                assert.throws(() => elements[id].krm(1, 0, 0));
                break;
            case 8:
                check(`case ${id} gravity`, elements[id].gravity(r.slice(1, 4)), r.slice(4, 37), 0, TOLERANCE);
                break;
            case 3: {
                const label = `case ${id} state ${r[1]}`;
                const st = elements[id].state(r.slice(2, 35), r.slice(35, 68));
                check(`${label} Fi`, st.forces, r.slice(68, 101), scale[id], TOLERANCE);
                check(`${label} K`, st.stiffness, r.slice(101, 1190), 0, TOLERANCE);
                check(`${label} R`, st.damping, r.slice(1190, 2279), 0, TOLERANCE);
                break;
            }
            case 13: {
                const q = elements[id].load(r.slice(1, 4), r.slice(4, 10));
                check(`case ${id} NF`, q.generalizedForce, r.slice(10, 43), 0, TOLERANCE);
                check(`case ${id} detJ`, [q.jacobian], [r[43]], 0, TOLERANCE);
                break;
            }
            case 4: {
                const s = elements[id].shape(r.slice(1, 4));
                check(`case ${id} shape`, [...s.n, ...s.nx, ...s.ny, ...s.nz], r.slice(4, 48), 0, TOLERANCE);
                break;
            }
            default:
                assert.fail(`record ${code}`);
        }
    }
    assert.deepEqual([counts[1], counts[2], counts[3], counts[4], counts[8], counts[10], counts[13]], [3, 3, 18, 15, 3, 3, 15]);
}

async function replayMesh() {
    const all = await rows(new URL("fea-ancf-3813-9-mesh.csv", import.meta.url));
    const spec = { lengthX: 0.25, lengthY: 0.3, lengthZ: 0.2, young: 3.0e7, poisson: 0.3, density: 1500, alpha: 0.002 };
    const build = async () => {
        const mesh = (await createAncfHexa3813x9(wasm)).mesh([0, 0, -9.81]);
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 5), force: r.slice(6, 9) }, r[5] === 1);
        for (const r of all.filter(r => r[0] === 9)) mesh.addNode({ coordinates: r.slice(2, 11) });
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement(r.slice(2, 11), spec);
        return mesh;
    };
    const free = all.filter(r => r[0] === 10 && r[5] === 0).map(r => r[1]);
    let mesh = await build();
    mesh.solveStatic();
    const state = mesh.state();
    let statics = 0;
    for (const r of all.filter(r => r[0] === 12)) {
        check(`static node ${r[1]}`, state.nodes[r[1]].coordinates, r.slice(2), 0, MESH_TOLERANCE);
        statics++;
    }
    mesh = await build();
    for (const i of free) mesh.setVelocity(i, [0, 0.05 * i, 0.1]);
    let steps = 0;
    for (const r of all.filter(r => r[0] === 13)) {
        mesh.step(0.002);
        const s = mesh.state();
        check("time", [s.time], r.slice(2, 3), 0, MESH_TOLERANCE);
        let at = 3;
        s.nodes.forEach((n, i) => {
            const got = [...n.coordinates, ...n.velocity];
            check(`step ${r[1]} node ${i}`, got, r.slice(at, at + got.length), 0, MESH_TOLERANCE);
            at += got.length;
        });
        assert.equal(at, r.length);
        steps++;
    }
    assert.equal(statics, 14);
    assert.equal(steps, 10);
}

async function rejections() {
    const api = await createAncfHexa3813x9(wasm);
    const x = [[0, 0, 0], [0.4, 0, 0], [0.4, 0.2, 0], [0, 0.2, 0], [0, 0, 0.1], [0.4, 0, 0.1], [0.4, 0.2, 0.1], [0, 0.2, 0.1], [0, 0, 0], [0, 0, 0], [0, 0, 0]].flat();
    const spec = { lengthX: 0.4, lengthY: 0.2, lengthZ: 0.1, young: 1e7, poisson: 0.3, density: 1000 };
    assert.throws(() => api.element(x, { ...spec, young: -1 }));
    assert.throws(() => api.element(x, { ...spec, lengthX: 0 }));
    assert.throws(() => api.element(x, { ...spec, alpha: -1 }));
    assert.throws(() => api.element(x.slice(1), spec));
    const e = api.element(x, spec);
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.ok(e.state(x).forces.every(v => Math.abs(v) < 1e-3));
    const mesh = api.mesh();
    mesh.setCompiledQuirks(true);
    assert.throws(() => mesh.addNode({ coordinates: [0, 0] }));
    assert.throws(() => mesh.addElement([0, 1, 2], spec));
    const corner = [0, 1, 2, 3, 4, 5, 6, 7].map(i => mesh.addNode({ coordinates: x.slice(3 * i, 3 * i + 3) }));
    const small = mesh.addNode({ coordinates: [0, 0, 0] });
    assert.throws(() => mesh.addElement([...corner, small], spec));
    const central = mesh.addNode({ coordinates: new Array(9).fill(0) });
    mesh.addElement([...corner, central], spec);
}

await replayElement();
await replayMesh();
await rejections();
console.log(`fea_ancf_3813_9: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
