// Edit current XYZ positions without moving the reference geometry or resetting loads.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0], velocity = [0.5, 0.25, -0.5];
const a = mesh.addNode(zero, true);
const b = mesh.addNode([1, 0, 0]);
mesh.addBar(a, b, { area: 0.25, density: 16, young: 256 });
mesh.setVelocity(b, velocity);
mesh.setLoad(b, [2, 4, -2]);
const left = [0.25, 0, 0], right = [1.5, 0, 0];
mesh.setPosition(a, left);
assert.equal(mesh.bar(0).force, -16);
const position = new Float64Array(right);
mesh.setPosition(b, position);
position.fill(0);
assert.deepEqual(mesh.node(a), { position: left, velocity: zero, mass: 2 });
assert.deepEqual(mesh.node(b), { position: right, velocity, mass: 2 });
assert.deepEqual(mesh.bar(0), {
    length: 1.25, restLength: 1, force: 16, strain: 0.25, stress: 64, mass: 4,
});

const snapshot = () => [mesh.time, mesh.node(a), mesh.node(b), mesh.bar(0),
    mesh.isFixed(a), mesh.isFixed(b)];
const before = snapshot();
mesh.setPositions([]);
assert.deepEqual(snapshot(), before);
function rejected(edit) {
    assert.throws(edit, RangeError);
    assert.deepEqual(snapshot(), before);
}
for (const id of [-1, 0.5, 2, 2 ** 32, NaN]) {
    rejected(() => mesh.setPosition(id, zero));
    rejected(() => mesh.setPositions([[a, zero], [id, right]]));
}
for (const bad of [null, [0, 1], [1, 2, 3, 4], [NaN, 0, 0], [0, Infinity, 0], [0, 0, "1"]]) {
    rejected(() => mesh.setPosition(b, bad));
    rejected(() => mesh.setPositions([[a, zero], [b, bad]]));
}
for (const edits of [null, [a, left], [[a]], [[b, zero, right]],
    [[a, zero], [a, right]], [[a, zero], [b, zero]]]) {
    rejected(() => mesh.setPositions(edits));
}

// Either edit alone collapses the bar. The batch has a valid final configuration.
rejected(() => mesh.setPosition(a, right));
rejected(() => mesh.setPosition(b, left));
mesh.setPositions([[a, right], [b, new Float64Array(left)]]);
assert.deepEqual(snapshot(), [0, { ...before[1], position: right },
    { ...before[2], position: left }, before[3], true, false]);
mesh.step(dt);
// Tension pulls B toward +X after the swap. The original load adds [2,4,-2] N.
const next = [velocity[0] + 9 * dt, velocity[1] + 2 * dt, velocity[2] - dt];
assert.deepEqual(mesh.node(b), {
    position: left.map((x, i) => x + dt * next[i]), velocity: next, mass: 2,
});
assert.deepEqual(mesh.node(a).position, right);
mesh.setPosition(a, [1, 2, 3]);
assert.equal(mesh.time, dt);
assert.equal(mesh.bar(0).restLength, 1);

// The raw interface must reject a malformed buffer before committing any record.
const wasm = (await WebAssembly.instantiate(module)).exports;
assert.ok(wasm.mesh_reset(...zero));
assert.equal(wasm.mesh_node(...zero, 1), 0);
assert.equal(wasm.mesh_node(1, 0, 0, 0), 1);
assert.equal(wasm.mesh_bar(0, 1, 0.25, 16, 256, 0), 0);
assert.ok(wasm.mesh_set_velocity(1, ...velocity));
assert.ok(wasm.mesh_set_position(0, ...left));
assert.ok(wasm.mesh_set_position(1, ...right));
const read = i => Array.from({ length: 7 }, (_, j) => wasm.mesh_read_node(i, j));
function batch(count, values) {
    const ptr = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer, ptr, values.length).set(values);
    return wasm.mesh_set_positions(count);
}
const original = [[...left, ...zero, 2], [...right, ...velocity, 2]];
const unchanged = () => assert.deepEqual([read(0), read(1)], original);
for (const id of [2, 0xffffffff]) assert.equal(wasm.mesh_set_position(id, ...zero), 0);
assert.equal(wasm.mesh_set_position(0, ...right), 0);
for (const id of [0, 2, -1, 0.5, 2 ** 32, NaN, Infinity]) {
    assert.equal(batch(2, [0, ...zero, id, ...left]), 0);
    unchanged();
}
for (const [x, y, z] of [[NaN, 0, 0], [0, Infinity, 0], [0, 0, -Infinity]]) {
    assert.equal(wasm.mesh_set_position(1, x, y, z), 0);
    assert.equal(batch(2, [0, ...zero, 1, x, y, z]), 0);
    unchanged();
}
const edits = [0, ...zero, 1, ...left];
for (const count of [0, 1, 3, 0x40000002, 0xffffffff]) {
    assert.equal(batch(count, edits), 0);
    unchanged();
}
assert.equal(batch(2, edits.slice(0, -1)), 0);
assert.equal(batch(2, [...edits, 0]), 0);
assert.equal(batch(2, [0, ...zero, 1, ...zero]), 0);
unchanged();
assert.ok(batch(2, [1, ...left, 0, ...right]));
assert.deepEqual(read(0), [...right, ...zero, 2]);
assert.deepEqual(read(1), [...left, ...velocity, 2]);
assert.equal(wasm.mesh_read_bar(0, 2), 16);
assert.equal(wasm.mesh_time(), 0);
