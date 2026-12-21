// Distinguish stopping motion from changing the reference configuration.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0], unit = [1, 0, 0];
const bar = { area: 0.25, density: 16, young: 256, damping: 1 / 8 };
const a = mesh.addNode(zero), b = mesh.addNode(unit, false, 2);
mesh.addBar(a, b, bar);
mesh.step(dt);
mesh.setLoad(b, [4, -8, 12]);
const left = [1, -2, 3], right = [3, -2, 3];
mesh.setPositions([[a, left], [b, right]]);
function pinMovingNode() {
    mesh.setFixed(a, false);
    mesh.setVelocity(a, [-1, 2, -3]);
    mesh.setFixedPreservingVelocity(a, true);
    mesh.setVelocity(b, [1, 2, 3]);
}
function stopped() {
    assert.equal(mesh.time, dt);
    assert.equal(mesh.isFixed(a), true);
    assert.equal(mesh.isFixed(b), false);
    assert.equal(mesh.pointMass(b), 2);
    assert.deepEqual(mesh.node(a), { position: left, velocity: zero, mass: 2 });
    assert.deepEqual(mesh.node(b), { position: right, velocity: zero, mass: 4 });
}
pinMovingNode();
// The 1 m extension gives 64 N and relative motion adds 16 N damping.
assert.equal(mesh.bar(0).force, 80);
mesh.forceToRest();
stopped();
assert.deepEqual(mesh.referencePosition(a), zero);
assert.deepEqual(mesh.referencePosition(b), unit);
assert.equal(mesh.bar(0).force, 64);
for (const id of [-1, 0.5, 2, 2 ** 32, NaN]) {
    assert.throws(() => mesh.referencePosition(id), RangeError);
}

pinMovingNode();
mesh.relax();
mesh.relax();
stopped();
assert.deepEqual(mesh.referencePosition(a), left);
assert.deepEqual(mesh.referencePosition(b), right);
// ChElementBar uses the updated X0 for force, but its diagnostic getters
// continue to measure strain and stress from the original setup length.
assert.deepEqual(mesh.bar(0), {
    length: 2, restLength: 1, force: 0, strain: 1, stress: 256, mass: 4,
});
// The original stiffness and damping still apply after relaxation.
mesh.setPosition(b, [3.25, -2, 3]);
mesh.setVelocity(b, unit);
assert.equal(mesh.bar(0).force, 16 + 8);
assert.equal(mesh.bar(0).stress, 320);
assert.deepEqual(mesh.referencePosition(b), right);
mesh.relax();
assert.equal(mesh.bar(0).restLength, 1);
assert.equal(mesh.bar(0).force, 0);
assert.deepEqual(mesh.referencePosition(b), [3.25, -2, 3]);
mesh.step(dt);
assert.equal(mesh.time, 2 * dt);
assert.deepEqual(mesh.node(a).position, left);
assert.deepEqual(mesh.node(b).velocity, [dt, -2 * dt, 3 * dt]);

// A flat tetrahedron cannot become the reference shape. A failed relaxation
// must also leave the adjacent bar and all stored velocities untouched.
mesh.reset();
const tetra = [zero, unit, [0, 1, 0], [0, 0, 1]];
const ids = tetra.map(p => mesh.addNode(p));
mesh.addBar(0, 1, bar);
mesh.addTetra(ids, { density: 24, young: 256, poisson: 0 });
mesh.setPositions([[1, [2, 0, 0]], [3, [0.25, 0.25, 0]]]);
mesh.setVelocity(1, unit);
const snapshot = () => [mesh.bar(0), mesh.stress(0),
    ...ids.map(i => [mesh.node(i), mesh.referencePosition(i)])];
const before = snapshot();
assert.throws(() => mesh.relax(), RangeError);
assert.deepEqual(snapshot(), before);
mesh.setPosition(3, [0, 0, 2]);
mesh.relax();
assert.deepEqual(mesh.stress(0), [0, 0, 0, 0, 0, 0]);
assert.equal(mesh.node(3).mass, 1);
assert.equal(mesh.node(1).mass, 3);
assert.equal(mesh.bar(0).restLength, 1);
assert.equal(mesh.bar(0).force, 0);
mesh.setPosition(3, [0, 0, 2.25]);
// Original shape gradients give 0.25 strain for the new displacement.
assert.equal(mesh.stress(0)[2], 64);

// Exercise the raw exports independently, including invalid component reads.
const wasm = (await WebAssembly.instantiate(module)).exports;
assert.ok(wasm.mesh_reset(...zero));
tetra.forEach((p, i) => assert.equal(wasm.mesh_node(...p, 0), i));
assert.equal(wasm.mesh_tetra(0, 1, 2, 3, 24, 256, 0), 0);
const reference = i => [0, 1, 2].map(axis => wasm.mesh_reference_position(i, axis));
for (const [id, axis] of [[4, 0], [0xffffffff, 1], [1, 3], [2, 0xffffffff]]) {
    assert.ok(Number.isNaN(wasm.mesh_reference_position(id, axis)));
}
assert.ok(wasm.mesh_set_position(3, 1, 2, 0));
assert.ok(wasm.mesh_set_velocity(3, 1, 2, 3));
assert.equal(wasm.mesh_relax(), 0);
assert.deepEqual(reference(3), tetra[3]);
assert.equal(wasm.mesh_read_node(3, 5), 3);
assert.equal(wasm.mesh_force_to_rest(), undefined);
assert.equal(wasm.mesh_read_node(3, 5), 0);
assert.deepEqual(reference(3), tetra[3]);
assert.ok(wasm.mesh_set_position(3, 1, 2, 3));
assert.ok(wasm.mesh_set_velocity(3, 4, 5, 6));
assert.ok(wasm.mesh_relax());
assert.deepEqual(reference(3), [1, 2, 3]);
assert.deepEqual([3, 4, 5].map(j => wasm.mesh_read_node(3, j)), zero);
