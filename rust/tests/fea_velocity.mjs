// Assign initial and live XYZ velocities through both mesh interfaces.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0];

for (const method of ["explicit", "implicit"]) {
    mesh.reset([0, 0, -8]);
    const a = mesh.addNode(zero, false, 2);
    const b = mesh.addNode([1, 0, 2], false, 4);
    const fixed = mesh.addNode([2, 1, 0], true);
    mesh.setLoad(a, [2, -4, 4]);
    const initial = new Float64Array([2, -1, 0.5]);
    mesh.setVelocity(a, initial);
    initial.fill(0);
    mesh.setVelocity(b, [-0.5, 0.25, 2]);
    mesh.setVelocity(fixed, zero);
    const anchor = mesh.node(fixed);
    mesh.step(dt, method);
    const va = [2 + dt, -1 - 2 * dt, 0.5 - 6 * dt];
    const vb = [-0.5, 0.25, 2 - 8 * dt];
    assert.deepEqual(mesh.node(a), { position: va.map(v => dt * v), velocity: va, mass: 2 });
    assert.deepEqual(mesh.node(b).velocity, vb);
    const snapshot = () => [mesh.time, mesh.node(a), mesh.node(b), mesh.node(fixed)];
    const before = snapshot();
    for (const id of [-1, 0.5, 3, 2 ** 32, NaN]) {
        assert.throws(() => mesh.setVelocity(id, zero), RangeError);
    }
    for (const bad of [null, [0, 1], [1, 2, 3, 4], [NaN, 0, 0], [0, Infinity, 0], [0, 0, "1"]]) {
        assert.throws(() => mesh.setVelocity(a, bad), RangeError);
    }
    assert.throws(() => mesh.setVelocity(fixed, [0, 0, 1]), RangeError);
    assert.deepEqual(snapshot(), before);

    // Replacing one velocity preserves both positions, time and the persistent load.
    mesh.setVelocity(a, zero);
    assert.deepEqual(snapshot(), [dt, { ...before[1], velocity: zero }, before[2], anchor]);
    mesh.step(dt, method);
    assert.equal(mesh.time, 2 * dt);
    assert.deepEqual(mesh.node(a).velocity, [dt, -2 * dt, -6 * dt]);
    assert.deepEqual(mesh.node(b).velocity, [-0.5, 0.25, 2 - 16 * dt]);
    assert.deepEqual(mesh.node(fixed), anchor);
}

// A 1 m bar has stiffness 64 N/m, damping 8 N s/m and 2 kg per node.
// Only relative axial velocity produces tension at the rest length.
mesh.reset();
mesh.addNode(zero);
mesh.addNode([1, 0, 0]);
const bar = { area: 0.25, density: 16, young: 256 };
mesh.addBar(0, 1, { ...bar, damping: 1 / 8 });
mesh.setVelocity(0, [-0.25, 2, 0]);
mesh.setVelocity(1, [-0.25, -2, 0]);
assert.equal(mesh.bar(0).force, 0);
mesh.setVelocity(1, [0.75, 2, 0]);
assert.equal(mesh.bar(0).force, 8);
assert.equal(mesh.bar(0).stress, 0);
mesh.step(dt);
assert.deepEqual(mesh.node(0).velocity, [0, 2, 0]);
assert.deepEqual(mesh.node(1).velocity, [0.5, 2, 0]);
assert.equal(mesh.bar(0).force, 6);

// A trial that collapses the bar must leave its starting velocity intact.
mesh.reset();
mesh.addNode(zero, true);
mesh.addNode([1, 0, 0]);
mesh.addBar(0, 1, bar);
mesh.setVelocity(1, [-1 / dt, 0, 0]);
const state = () => [mesh.time, mesh.node(0), mesh.node(1), mesh.bar(0)];
const saved = state();
assert.throws(() => mesh.step(dt), RangeError);
assert.deepEqual(state(), saved);
mesh.setVelocity(1, [-1, 0, 0]);
mesh.step(dt);
assert.equal(mesh.bar(0).length, 1 - dt);

// Bypass the wrapper to check the raw setter and rejection paths.
const wasm = (await WebAssembly.instantiate(module)).exports;
assert.ok(wasm.mesh_reset(...zero));
assert.equal(wasm.mesh_node_with_mass(...zero, 0, 1), 0);
assert.equal(wasm.mesh_node(1, 0, 0, 1), 1);
const read = i => Array.from({ length: 7 }, (_, j) => wasm.mesh_read_node(i, j));
assert.ok(wasm.mesh_set_velocity(0, 1, -2, 3));
assert.ok(wasm.mesh_set_velocity(1, ...zero));
for (const id of [2, 0xffffffff]) assert.equal(wasm.mesh_set_velocity(id, ...zero), 0);
for (let i = 0; i < 3; i++) {
    assert.equal(wasm.mesh_set_velocity(1, ...zero.with(i, 1)), 0);
    for (const bad of [NaN, Infinity, -Infinity]) {
        assert.equal(wasm.mesh_set_velocity(0, ...zero.with(i, bad)), 0);
    }
}
assert.deepEqual(read(0), [0, 0, 0, 1, -2, 3, 1]);
assert.ok(wasm.mesh_step(dt, 0));
assert.deepEqual(read(0), [dt, -2 * dt, 3 * dt, 1, -2, 3, 1]);
assert.deepEqual(read(1), [1, 0, 0, 0, 0, 0, 0]);
