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
