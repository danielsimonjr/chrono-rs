// Lumped XYZ point masses, including nodes with no attached elements.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh, createSpatialNetwork, createTrussNetwork } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, gravity = [0, 0, -8], load = [2, -4, 4];
const start = [1, -2, 3], acceleration = [1, -2, -6];
const bar = { area: 0.25, density: 16, young: 400 };

// A constant acceleration gives an exact velocity for all these schemes.
// Position uses the incoming, average or outgoing velocity over each step.
for (const [method, shift] of [["explicit", 1], ["implicit", 1], ["euler", -1], ["heun", 0], ["rk4", 0]]) {
    mesh.reset(gravity);
    const free = mesh.addNode(start, false, 2);
    const fixed = mesh.addNode([0, 0, 0], true, 5);
    mesh.setLoad(free, load);
    mesh.setLoad(fixed, load);
    const anchor = mesh.node(fixed);
    assert.equal(anchor.mass, 5);
    for (let n = 1; n <= 8; n++) {
        mesh.step(dt, method);
        assert.equal(mesh.time, n * dt);
        assert.deepEqual(mesh.node(fixed), anchor);
        const node = mesh.node(free);
        assert.equal(node.mass, 2);
        for (let i = 0; i < 3; i++) {
            const x = start[i] + acceleration[i] * dt * dt * n * (n + shift) / 2;
            assert.ok(Math.abs(node.position[i] - x) < 1e-13);
            assert.ok(Math.abs(node.velocity[i] - acceleration[i] * n * dt) < 1e-13);
        }
    }
}

// Invalid insertions never consume an ID. A free zero-mass node can
// acquire its mass from an element after a failed integration attempt.
mesh.reset();
for (const mass of [-1, NaN, Infinity, -Infinity, null, false, "1", {}]) {
    assert.throws(() => mesh.addNode(start, false, mass), RangeError);
}
assert.throws(() => mesh.addNode(start, 0, 1), RangeError);
assert.throws(() => mesh.addNode([0, NaN, 0], true, 2), RangeError);
assert.equal(mesh.addNode(start, undefined, 2), 0);
assert.equal(mesh.addNode([0, 0, 0]), 1);
assert.equal(mesh.addNode([1, 0, 0], true, 0), 2);
mesh.setLoad(0, load);
const snapshot = () => [mesh.time, mesh.node(0), mesh.node(1), mesh.node(2)];
const saved = snapshot();
for (const method of ["explicit", "implicit"]) {
    assert.throws(() => mesh.step(dt, method), RangeError);
    assert.deepEqual(snapshot(), saved);
}
mesh.addBar(1, 2, bar);
mesh.step(dt);
assert.deepEqual(mesh.node(0).velocity, [dt, -2 * dt, 2 * dt]);
assert.equal(mesh.time, dt);

// Changing mass must preserve the moving node's pose, rates and load.
// A massless free node is legal until the next attempted step.
const moving = snapshot();
for (const id of [-1, 0.5, 3, 2 ** 32, NaN]) {
    assert.throws(() => mesh.pointMass(id), RangeError);
    assert.throws(() => mesh.setPointMass(id, 1), RangeError);
}
for (const mass of [-1, NaN, Infinity, -Infinity, null, false, "1", undefined]) {
    assert.throws(() => mesh.setPointMass(0, mass), RangeError);
}
assert.deepEqual(snapshot(), moving);
assert.deepEqual([0, 1, 2].map(i => mesh.pointMass(i)), [2, 0, 0]);
mesh.setPointMass(0, 0);
assert.equal(mesh.pointMass(0), 0);
assert.throws(() => mesh.step(dt), RangeError);
assert.deepEqual(snapshot(), [dt, { ...moving[1], mass: 0 }, moving[2], moving[3]]);
mesh.setPointMass(0, 4);
mesh.step(dt);
assert.equal(mesh.time, 2 * dt);
assert.deepEqual(mesh.node(0).velocity, [1.5 * dt, -3 * dt, 3 * dt]);

// A unit-length bar contributes 2 kg to each endpoint. The tetrahedron
// has volume 1/6 and contributes another 1 kg to all four corners.
mesh.reset();
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ids = points.map((p, i) => mesh.addNode(p, i !== 0, i + 0.5));
const masses = () => ids.map(id => mesh.node(id).mass);
mesh.addBar(0, 1, bar);
assert.deepEqual(masses(), [2.5, 3.5, 2.5, 3.5]);
assert.equal(mesh.bar(0).mass, 4);
mesh.addTetra(ids, { density: 24, young: 6000, poisson: 0 });
assert.deepEqual(masses(), [3.5, 4.5, 3.5, 4.5]);
assert.deepEqual(ids.map(i => mesh.pointMass(i)), [0.5, 1.5, 2.5, 3.5]);
// None of the 3 kg from the elements can be represented alongside this
// point mass. Removing it must recover both element contributions.
mesh.setPointMass(0, 2 ** 60);
assert.equal(mesh.node(0).mass, 2 ** 60);
mesh.setPointMass(0, 0);
mesh.setPointMass(1, 0);
assert.deepEqual(masses(), [3, 3, 3.5, 4.5]);
mesh.setPointMass(0, 0.5);
assert.equal(mesh.pointMass(0), 0.5);
assert.equal(mesh.node(0).mass, 3.5);
mesh.setLoad(0, [3.5, -3.5, 7]);
mesh.step(dt);
assert.deepEqual(mesh.node(0).velocity, [dt, -dt, 2 * dt]);

// Bypass JS validation, including passing flags that would truncate
// to valid booleans if the raw ABI accepted only their low byte.
const wasm = (await WebAssembly.instantiate(module)).exports;
assert.ok(wasm.mesh_reset(...gravity));
for (const flag of [-1, 2, 256, 257, 0xffffffff]) {
    assert.equal(wasm.mesh_node_with_mass(...start, flag, 2), -1);
}
for (const mass of [-1, NaN, Infinity, -Infinity]) {
    assert.equal(wasm.mesh_node_with_mass(...start, 0, mass), -1);
}
assert.equal(wasm.mesh_node_with_mass(NaN, 0, 0, 1, 2), -1);
assert.equal(wasm.mesh_node_with_mass(...start, 0, 2), 0);
assert.equal(wasm.mesh_node_with_mass(0, 0, 0, 1, 5), 1);
assert.equal(wasm.mesh_node(1, 0, 0, 1), 2);
assert.equal(wasm.mesh_node_with_mass(0, 1, 0, 1, 0), 3);
assert.deepEqual([0, 1, 2, 3].map(i => wasm.mesh_read_node(i, 6)), [2, 5, 0, 0]);
assert.ok(wasm.mesh_load(0, ...load));
assert.ok(wasm.mesh_step(dt, 0));
assert.deepEqual([3, 4, 5].map(j => wasm.mesh_read_node(0, j)), acceleration.map(a => a * dt));
assert.equal(wasm.mesh_read_node(1, 5), 0);

// Check both directions of precision loss at the raw ABI. A huge point
// mass can hide a bar, and a huge bar can hide a small point mass.
for (const id of [4, 0xffffffff]) {
    assert.ok(Number.isNaN(wasm.mesh_point_mass(id)));
    assert.equal(wasm.mesh_set_point_mass(id, 2), 0);
}
for (const bad of [-1, NaN, Infinity, -Infinity]) {
    assert.equal(wasm.mesh_set_point_mass(0, bad), 0);
}
assert.equal(wasm.mesh_point_mass(0), 2);
assert.equal(wasm.mesh_read_node(0, 6), 2);
assert.equal(wasm.mesh_time(), dt);
assert.ok(wasm.mesh_set_point_mass(1, 2 ** 60));
assert.equal(wasm.mesh_bar(1, 2, bar.area, bar.density, bar.young, 0), 0);
assert.ok(wasm.mesh_set_point_mass(1, 0));
assert.equal(wasm.mesh_point_mass(1), 0);
assert.equal(wasm.mesh_read_node(1, 6), 2);
assert.equal(wasm.mesh_bar(1, 3, 1, Number.MAX_VALUE, bar.young, 0), 1);
assert.ok(wasm.mesh_set_point_mass(3, 7));
// Finite inputs can still overflow when added. Reject without losing
// the previously stored point mass or changing the assembled total.
assert.equal(wasm.mesh_set_point_mass(3, Number.MAX_VALUE), 0);
assert.equal(wasm.mesh_point_mass(3), 7);
assert.equal(wasm.mesh_read_node(3, 6), Number.MAX_VALUE / 2);

// Nonlinear networks snapshot the same mass, including isolated free nodes.
for (const create of [createTrussNetwork, createSpatialNetwork]) {
    const nodes = [{ position: start, mass: 2, load }];
    const network = await create(module, { nodes, gravity });
    network.initialize();
    assert.deepEqual([...network.state().acceleration], acceleration);
    network.step(dt, [0, 0, 0]);
    assert.deepEqual([...network.state().velocity], acceleration.map(a => a * dt));
    await assert.rejects(create(module, { nodes: [{ position: start, mass: -1 }] }), RangeError);
    await assert.rejects(create(module, { nodes: [{ position: start }] }), RangeError);
}

// A network snapshots the initial velocity, including its damping force.
for (const create of [createTrussNetwork, createSpatialNetwork]) {
    const anchor = { position: [0, 0, 0], fixed: true };
    const tip = { position: [1, 0, 0], velocity: [0.5, 0, 0] };
    const bars = [{ a: 0, b: 1, area: 2, density: 1, young: 50, damping: 0.1 }];
    const moving = await create(module, { nodes: [anchor, tip], bars });
    assert.deepEqual([...moving.state().velocity], tip.velocity);
    assert.equal(moving.bar(0).force, 5);
    assert.equal(moving.state().acceleration[0], -5);
    await assert.rejects(create(module, {
        nodes: [{ ...anchor, velocity: [1, 0, 0] }, tip], bars,
    }), RangeError);
}
