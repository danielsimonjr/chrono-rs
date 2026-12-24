// Node-to-body loads of the mixed mesh through WebAssembly: the fixture of fea_mixed_loads.rs (three
// ChLoadNodeXYZBodySpring, a ChLoadNodeXYZRotBodyBushingMate and a ChLoadNodeXYZRotBodyBushingGeneric on a free body,
// src/tests/rust/fea-mixed-loads.sh), the limits of the exports and the state after rejected calls.
// Tolerances as in fea_mixed_loads.rs: 2e-8 on the states and on the load outputs (largest errors 8.3e-9 and 6.2e-9),
// as the backward differences of the stiff loads magnify last-bit differences of Q by 1e8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const STATE_TOL = 2e-8;
const FORCE_TOL = 2e-8;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-mixed-loads.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kinds = { 0: ["xyz", 3, 3], 3: ["xyzrot", 7, 6], 4: ["xyzrot", 7, 6] };

async function build(stiff = [true, true, false]) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    for (const r of rows.filter(r => r[0] === 1)) {
        const [kind, np, nv] = kinds[r[2]];
        assert.equal(mesh.addNode(kind, { x: r.slice(3, 3 + np), v: r.slice(3 + np, 3 + np + nv) }), r[1]);
    }
    const diagonal = (a, b, c) => [[a, 0, 0], [0, b, 0], [0, 0, c]];
    mesh.setMass(0, 2, diagonal(0.02, 0.03, 0.04));
    mesh.setMass(5, 0.5, diagonal(0.001, 0.002, 0.003));
    mesh.setMass(6, 0.4, diagonal(0.002, 0.002, 0.002));
    mesh.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    const at = [[-0.1, -0.1, 0], [0.1, -0.1, 0], [-0.1, 0.1, 0]];
    const c = [[200, 1, 0.25], [300, 2, 0.28], [400, 3, 0.31]];
    for (let i = 0; i < 3; i++) {
        assert.equal(mesh.addBodySpring(1 + i, 0, { stiffness: c[i][0], damping: c[i][1], rest: c[i][2], stiff: stiff[i], application: at[i] }), i);
    }
    mesh.addBodyBushing(5, 0, {
        kind: "mate", position: [0.2, 0, 0.3], stiffness: [500, 600, 700], damping: [1, 1.5, 2],
        rotationalStiffness: [5, 6, 7], rotationalDamping: [0.01, 0.02, 0.03],
    });
    const stiffness = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => (i === j ? (i < 3 ? 400 : 3) : 0)));
    stiffness[0][4] = stiffness[4][0] = 30;
    const damping = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => (i === j ? 0.5 : 0)));
    mesh.addBodyBushing(6, 0, { kind: "generic", position: [-0.2, 0, 0.3], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)], stiffness, damping });
    return mesh;
}

const nodeKinds = [4, 0, 0, 0, 0, 3, 3];
function replay(mesh) {
    let state = 0, force = 0;
    const record = step => rows.find(r => r[0] === 2 && r[1] === step);
    for (let step = 1; step <= 60; step++) {
        mesh.step(1e-3);
        const r = record(step);
        let k = 3;
        nodeKinds.forEach((kind, n) => {
            const [name, np, nv] = kinds[kind];
            const { x, v } = mesh.node(n, name);
            [...x, ...v].forEach((a, i) => { state = Math.max(state, Math.abs(a - r[k + i])); });
            k += np + nv;
        });
        if (step > 1) {
            const o = record(step - 1).slice(k);
            for (let i = 0; i < 5; i++) {
                const { force: f, torque: t } = mesh.bodyLoadOutput(i);
                const [start, len] = i < 3 ? [3 * i, 3] : [9 + 6 * (i - 3), 6];
                [...f, ...t].slice(0, len).forEach((a, j) => { force = Math.max(force, Math.abs(a - o[start + j])); });
            }
        }
    }
    return [state, force];
}

{
    const [state, force] = replay(await build());
    console.log("largest errors", state.toExponential(2), force.toExponential(2));
    assert.ok(state <= STATE_TOL && force <= FORCE_TOL);
}

// Without the Jacobians of the stiff springs the steps leave the tolerance.
{
    const [state] = replay(await build([false, false, false]));
    assert.ok(state > 100 * STATE_TOL);
}

// Rejections leave the mesh unchanged.
{
    const mesh = await build();
    const before = Array.from(mesh.residual());
    const spherical = { kind: "spherical", position: [0, 0, 0.3], stiffness: [1, 1, 1], damping: [0, 0, 0] };
    assert.throws(() => mesh.addBodySpring(5, 0, { stiffness: 1 }));
    assert.throws(() => mesh.addBodySpring(1, 2, { stiffness: 1 }));
    assert.throws(() => mesh.addBodySpring(1, 9, { stiffness: 1 }));
    assert.throws(() => mesh.addBodySpring(1, 0, { stiffness: Infinity }));
    assert.throws(() => mesh.addBodySpring(1, 0, { stiffness: 1, application: [0, 0] }));
    assert.throws(() => mesh.addBodyBushing(1, 0, spherical));
    assert.throws(() => mesh.addBodyBushing(5, 5, spherical));
    assert.throws(() => mesh.addBodyBushing(5, 0, { ...spherical, kind: "plastic" }));
    assert.throws(() => mesh.addBodyBushing(5, 0, { kind: "generic", position: [0, 0, 0], stiffness: [[1]], damping: [[1]] }));
    assert.throws(() => mesh.bodyLoadOutput(5));
    assert.deepEqual(Array.from(mesh.residual()), before);
    const [state, force] = replay(mesh);
    assert.ok(state <= STATE_TOL && force <= FORCE_TOL);
}
console.log("fea_mixed_loads.mjs: ok");
