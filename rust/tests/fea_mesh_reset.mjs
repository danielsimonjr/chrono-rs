// ChMesh::ResetInitialization, SyncCollisionModels, IsCollisionEnabled and the timers of ChMesh through WebAssembly: the
// fixture and the tolerances of fea_mesh_reset.rs (src/tests/rust/fea-mesh-reset.sh).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";
import { table } from "./common/fea_mixed.mjs";

const [FORCE, FRAME] = [1e-11, 1e-15];
// Bounds of the positions and velocities by element: the cable and the 3833 shell have their own, as in fea_mesh_reset.rs.
const STATE = Array.from({ length: 8 }, (_, e) => e === 2 ? [1e-9, 1e-6] : e === 5 ? [2e-12, 3e-9] : [1e-13, 1e-10]);
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = await table("fea-mesh-reset.csv");
const record = id => rows.find(r => r[0] === id).slice(1);
const kinds = ["xyz", "xyzD", "xyzDD", "xyzrot", "xyzDDD"];
const widths = [[3, 3], [6, 6], [9, 9], [7, 6], [12, 12]];
const split = r => ({ x: r.slice(4, 4 + widths[r[2]][0]), v: r.slice(4 + widths[r[2]][0]) });
const elements = [[0, 4], [4, 6], [6, 8], [8, 10], [10, 14], [14, 22], [22, 26], [26, 28]];

async function scene() {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    // The beam builder adds the last two nodes.
    for (const r of rows.filter(r => r[0] === 1 && r[1] < 26)) {
        assert.equal(mesh.addNode(kinds[r[2]], split(r), r[3] === 1), r[1]);
    }
    const nodes = e => Array.from({ length: elements[e][1] - elements[e][0] }, (_, i) => elements[e][0] + i);
    mesh.addTetra(nodes(0), { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    mesh.addBar(nodes(1), { area: 1e-4, density: 2000, young: 1e7, damping: 0.002 });
    mesh.addCable(nodes(2), { diameter: 0.02, density: 1500, young: 1e7, alpha: 0.003 });
    mesh.addEulerBeam(nodes(3), { up: [0, 0, 1], widthY: 0.02, widthZ: 0.03, density: 1200, young: 1e8, shear: 4e7, alpha: 0.2, beta: 0.001 });
    const layers = [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3 }, { thickness: 0.02, angle: 0.4, density: 700, young: 2e6, poisson: 0.2 }];
    mesh.addShellAncf(nodes(4), { lengthX: 0.3, lengthY: 0.3, alpha: 0.01, layers });
    mesh.addShell3833(nodes(5), { alpha: 0.01, layers: [{ thickness: 0.02, density: 500, young: 5e6, poisson: 0.3 }] });
    mesh.addReissner(nodes(6), { layers: [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3, damping: 0.01 }], compiledQuirks: true });
    const beam = mesh.buildAncfBeam({ count: 1, a: [7, 0, 0], b: [7.4, 0, 0], height: 0.05, width: 0.04,
        gradients: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], density: 800, young: 1e6, poisson: 0.3, k1: 0.85, k2: 0.85, alpha: 0.01, fixFirst: true });
    assert.deepEqual(beam, { nodes: [26, 27], elements: [7] });
    return mesh;
}

const move = mesh => {
    for (const r of rows.filter(r => r[0] === 2)) mesh.setNodeState(r[1], { ...split(r), a: split(r).v.map(() => 0) });
};
let force = 0;
const state = STATE.map(() => [0, 0]);
const forces = (mesh, id) => {
    const got = mesh.residual(), expected = record(id);
    assert.equal(got.length, expected.length);
    let at = 0;
    for (const [e, [first, end]] of elements.entries()) {
        // The first node of each element is fixed.
        const n = rows.filter(r => r[0] === 1 && r[1] > first && r[1] < end).reduce((n, r) => n + widths[r[2]][1], 0);
        const r = expected.slice(at, at + n);
        const error = Math.max(...r.map((x, i) => Math.abs(x - got[at + i]))) / Math.max(...r.map(Math.abs));
        assert.ok(error <= FORCE, `record ${id}, element ${e}: ${error}`);
        force = Math.max(force, error);
        at += n;
    }
    assert.equal(at, got.length);
};
const steps = (mesh, id) => {
    for (let k = 1; k <= 5; k++) {
        mesh.step(1e-3);
        const { x, v } = mesh.state(), expected = record(id + k), at = [0, x.length];
        assert.equal(x.length + v.length, expected.length);
        const got = [...x, ...v];
        for (const [e, [first, end]] of elements.entries()) {
            for (const r of rows.filter(r => r[0] === 1 && r[1] > first && r[1] < end)) {
                for (const part of [0, 1]) {
                    for (let n = widths[r[2]][part]; n > 0; n--, at[part]++) {
                        const error = Math.abs(got[at[part]] - expected[at[part]]);
                        assert.ok(error <= STATE[e][part], `record ${id} + ${k}, element ${e}: ${error}`);
                        state[e][part] = Math.max(state[e][part], error);
                    }
                }
            }
        }
        assert.deepEqual(at, [x.length, expected.length]);
    }
};

const mesh = await scene();
move(mesh);
forces(mesh, 3);
mesh.resetInitialization();
forces(mesh, 4);
steps(mesh, 10);
mesh.resetInitialization();
forces(mesh, 5);

// SyncCollisionModels.
{
    const material = { friction: 0.6, restitution: 0.4, young: 2e5, poisson: 0.3 };
    mesh.setContact({ envelope: 0, margin: 0.01 });
    mesh.addNodeCloud([0, 1, 2, 3], 0.01, material);
    mesh.addNodeCloud([8, 9], 0.02, material);
    let largest = 0;
    const models = [0, 1].map(s => mesh.collisionModels(s));
    assert.deepEqual(models.map(m => m.length), [4, 2]);
    for (const [, surface, node, ...frame] of rows.filter(r => r[0] === 8)) {
        const { position, rotation } = models[surface][node - [0, 8][surface]];
        largest = Math.max(largest, ...[...position, ...rotation].map((x, i) => Math.abs(x - frame[i])));
    }
    assert.ok(largest <= FRAME, `frames ${largest}`);
    assert.throws(() => mesh.collisionModels(2));
    assert.throws(() => mesh.collisionModels(-1));
    console.log(`largest frame error ${largest}`);
}

// The documented result: the reference of every element is the current state.
{
    const mesh = await scene();
    move(mesh);
    mesh.setCompiledQuirks(false);
    mesh.resetInitialization();
    mesh.setCompiledQuirks(true);
    forces(mesh, 6);
    steps(mesh, 20);
}

// Four nodes in one plane give no tetrahedron; the elements keep their reference after the refused reset.
{
    const mesh = await scene();
    mesh.setNodeState(3, { x: [0.2, 0.1, 0], v: [0, 0, 0], a: [0, 0, 0] });
    for (const quirks of [true, false]) {
        mesh.setCompiledQuirks(quirks);
        assert.throws(() => mesh.resetInitialization());
    }
    move(mesh);
    mesh.setCompiledQuirks(true);
    forces(mesh, 3);
}

// The timers take the readings of the clock: here each one is a second after the last.
{
    const [enabled, internal, jacobian, ...reset] = record(7);
    const mesh = await scene(), plain = await scene();
    assert.equal(Number(mesh.isCollisionEnabled()), enabled);
    plain.step(1e-3);
    assert.deepEqual(plain.timers(), { internalForces: 0, jacobianLoad: 0 });
    let seconds = 0;
    const clock = () => 1000 * seconds++;
    mesh.step(1e-3, { clock });
    assert.deepEqual(mesh.state(), plain.state());
    mesh.step(1e-3, { clock });
    assert.deepEqual(mesh.timers(), { internalForces: 2, jacobianLoad: 2 });
    assert.deepEqual([internal, jacobian], [1, 1]);
    mesh.resetTimers();
    assert.deepEqual(Object.values(mesh.timers()), reset);
    const before = mesh.state();
    // A clock that throws ends the step before it changes the mesh; so does an invalid step size.
    assert.throws(() => mesh.step(1e-3, { clock: () => { if (seconds++ > 9) throw new Error("clock"); return seconds; } }));
    assert.throws(() => mesh.step(0, { clock }));
    assert.throws(() => mesh.step(1e-3, { clock: 1 }));
    assert.deepEqual(mesh.state(), before);
}
console.log(`largest force error ${force}, state errors ${JSON.stringify(state)}`);
