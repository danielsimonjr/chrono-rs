// Pin moving XYZ nodes at their current position, with or without retaining velocity.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0];

for (const method of ["explicit", "implicit"]) {
    mesh.reset([0, 0, -8]);
    const id = mesh.addNode(zero, false, 2);
    const other = mesh.addNode([1, 2, 3], false, 1);
    mesh.setVelocity(id, [1, -1, 2]);
    mesh.setLoad(id, [2, -4, 4]);
    mesh.step(dt, method);
    assert.equal(mesh.isFixed(id), false);
    const snapshot = () => [mesh.time, mesh.isFixed(id), mesh.node(id), mesh.node(other)];
    const moving = snapshot();
    assert.notDeepEqual(moving[2].position, zero);
    for (const bad of [-1, 0.5, 2, 2 ** 32, NaN]) {
        assert.throws(() => mesh.isFixed(bad), RangeError);
        assert.throws(() => mesh.setFixed(bad, true), RangeError);
        assert.throws(() => mesh.setFixedPreservingVelocity(bad, true), RangeError);
    }
    for (const bad of [0, 1, "true", null, undefined, {}]) {
        assert.throws(() => mesh.setFixed(id, bad), RangeError);
        assert.throws(() => mesh.setFixedPreservingVelocity(id, bad), RangeError);
    }
    mesh.setFixed(id, false);
    assert.deepEqual(snapshot(), moving);
    mesh.setFixed(id, true);
    const pinned = { ...moving[2], velocity: zero };
    assert.deepEqual(snapshot(), [dt, true, pinned, moving[3]]);
    assert.throws(() => mesh.setVelocity(id, [0, 1, 0]), RangeError);
    mesh.setFixed(id, true);
    mesh.step(dt, method);
    assert.deepEqual(mesh.node(id), pinned);
    assert.equal(mesh.node(other).velocity[2], -16 * dt);

    mesh.setFixed(id, false);
    assert.equal(mesh.isFixed(id), false);
    assert.deepEqual(mesh.node(id), pinned);
    mesh.step(dt, method);
    // The original load and gravity still act after release.
    const velocity = [dt, -2 * dt, -6 * dt];
    const position = pinned.position.map((x, i) => x + dt * velocity[i]);
    assert.deepEqual(mesh.node(id), { position, velocity, mass: 2 });
    assert.equal(mesh.time, 3 * dt);

    // Retaining velocity pins the position without integrating the load
    // or gravity on this node. Release resumes from the saved velocity.
    const held = mesh.node(id);
    mesh.setFixedPreservingVelocity(id, true);
    mesh.setFixedPreservingVelocity(id, true);
    const locked = snapshot();
    assert.throws(() => mesh.setFixedPreservingVelocity(id, 0), RangeError);
    assert.deepEqual(snapshot(), locked);
    mesh.step(dt, method);
    assert.equal(mesh.isFixed(id), true);
    assert.deepEqual(mesh.node(id), held);
    mesh.setFixedPreservingVelocity(id, false);
    assert.equal(mesh.isFixed(id), false);
    assert.deepEqual(mesh.node(id), held);
    mesh.step(dt, method);
    const resumed = velocity.map(v => 2 * v);
    assert.deepEqual(mesh.node(id), {
        position: held.position.map((x, i) => x + dt * resumed[i]), velocity: resumed, mass: 2,
    });
    assert.equal(mesh.time, 5 * dt);
}

// A retained velocity still contributes to damping. Ordinary pinning
// removes the viscous force even when the node is already fixed.
// A projected link with two pinned ends must fail without advancing time.
mesh.reset();
mesh.addNode(zero, true);
mesh.addNode([1, 0, 0]);
mesh.addBar(0, 1, { area: 0.25, density: 16, young: 256, damping: 1 / 8 });
mesh.setVelocity(1, [1, 0, 0]);
mesh.step(dt);
assert.equal(mesh.bar(0).force, 9);
mesh.setFixedPreservingVelocity(1, true);
assert.equal(mesh.isFixed(1), true);
assert.equal(mesh.bar(0).force, 9);
mesh.setFixed(1, true);
assert.deepEqual(mesh.node(1).velocity, zero);
assert.equal(mesh.bar(0).force, 3);
const state = () => [mesh.time, mesh.node(0), mesh.node(1), mesh.bar(0), mesh.isFixed(0), mesh.isFixed(1)];
const before = state();
assert.throws(() => mesh.stepProjected(dt, [[0, 1]]), RangeError);
assert.deepEqual(state(), before);
mesh.setFixed(1, false);
const [reaction] = mesh.stepProjected(dt, [[0, 1]], { stabilization: 0 });
assert.equal(reaction[0], -3);
assert.deepEqual(mesh.node(1), before[2]);
assert.equal(mesh.time, 2 * dt);

// Raw flags are u32. Invalid high bits must not alias 0 or 1.
const wasm = (await WebAssembly.instantiate(module)).exports;
assert.ok(wasm.mesh_reset(...zero));
assert.equal(wasm.mesh_node_with_mass(...zero, 0, 1), 0);
assert.ok(wasm.mesh_set_velocity(0, 2, -3, 1));
assert.ok(wasm.mesh_step(dt, 0));
const read = () => Array.from({ length: 7 }, (_, j) => wasm.mesh_read_node(0, j));
for (const id of [1, 0xffffffff]) {
    assert.equal(wasm.mesh_is_fixed(id), -1);
    assert.equal(wasm.mesh_set_fixed(id, 1), 0);
    assert.equal(wasm.mesh_set_fixed_preserving_velocity(id, 1), 0);
}
for (const flag of [2, 256, 257, 0xffffffff]) {
    assert.equal(wasm.mesh_set_fixed(0, flag), 0);
    assert.equal(wasm.mesh_set_fixed_preserving_velocity(0, flag), 0);
    assert.equal(wasm.mesh_is_fixed(0), 0);
}
assert.ok(wasm.mesh_set_fixed(0, 0));
assert.equal(wasm.mesh_is_fixed(0), 0);
assert.deepEqual(read(), [2 * dt, -3 * dt, dt, 2, -3, 1, 1]);
const held = read();
assert.ok(wasm.mesh_set_fixed_preserving_velocity(0, 1));
assert.equal(wasm.mesh_set_fixed_preserving_velocity(0, 256), 0);
assert.equal(wasm.mesh_is_fixed(0), 1);
assert.ok(wasm.mesh_step(dt, 0));
assert.deepEqual(read(), held);
assert.ok(wasm.mesh_step(dt, 1));
assert.deepEqual(read(), held);
assert.ok(wasm.mesh_set_fixed_preserving_velocity(0, 0));
assert.equal(wasm.mesh_is_fixed(0), 0);
assert.deepEqual(read(), held);
assert.ok(wasm.mesh_set_fixed_preserving_velocity(0, 1));
assert.ok(wasm.mesh_set_fixed(0, 1));
assert.equal(wasm.mesh_is_fixed(0), 1);
assert.deepEqual(read(), [2 * dt, -3 * dt, dt, 0, 0, 0, 1]);
assert.ok(wasm.mesh_set_fixed(0, 0));
assert.equal(wasm.mesh_is_fixed(0), 0);
assert.ok(wasm.mesh_step(dt, 0));
assert.deepEqual(read(), [2 * dt, -3 * dt, dt, 0, 0, 0, 1]);

// A moved support prescribes displacement in the reference stiffness solve.
{
    mesh.reset();
    const joint = mesh.addNode(zero);
    const support = mesh.addNode([-1, 0, 0]);
    for (const id of [support, mesh.addNode([0, -1, 0], true), mesh.addNode([0, 0, -1], true)]) {
        mesh.addBar(joint, id, { area: 1, density: 2, young: 64 });
    }
    mesh.setVelocity(support, [1, 0, 0]);
    mesh.step(dt);
    mesh.setFixed(support, true);
    mesh.solveStatic();
    assert.deepEqual(mesh.node(support).position, [dt - 1, 0, 0]);
    assert.deepEqual(mesh.node(joint).position, [dt, 0, 0]);
    mesh.setFixed(joint, true);
    mesh.solveStatic();
    mesh.step(dt, "implicit");
    assert.equal(mesh.time, 2 * dt);
    assert.deepEqual(mesh.node(joint).position, [dt, 0, 0]);
}

const reference = await readFile(new URL("./fea-bar-fixed-velocity.csv", import.meta.url), "utf8");
for (const row of reference.trim().split("\n")) {
    const [implicit, initial, x, speed, tip, velocity, force] = row.split(",").map(Number);
    mesh.reset();
    mesh.addNode(zero);
    mesh.addNode([1, 0, 0]);
    mesh.addBar(0, 1, { area: 1, density: 2, young: 64, damping: 0.125 });
    mesh.setVelocity(0, [0.375, 0, 0]);
    mesh.setFixedPreservingVelocity(0, true);
    mesh.setVelocity(1, [initial, 0, 0]);
    mesh.step(dt, implicit ? "chronoImplicit" : "explicit");
    assert.deepEqual(mesh.node(0).position, [x, 0, 0]);
    assert.deepEqual(mesh.node(0).velocity, [speed, 0, 0]);
    assert.ok(Math.abs(mesh.node(1).position[0] - tip) < 1e-14);
    assert.ok(Math.abs(mesh.node(1).velocity[0] - velocity) < 1e-14);
    assert.ok(Math.abs(mesh.bar(0).force - force) < 1e-13);
}
