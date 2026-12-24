// Check explicit and projected dynamics in a rotated tetrahedron.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, q = 1 / 8, v = 1 / 4;
const reference = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const tip = x => [3, 5 + x, 5];
const methods = ["explicit", "euler", "heun", "rk4"];

// Rotate +90 degrees about Z and translate. Only the local X tip is free.
// Density 24 gives 1 kg per node. With zero Poisson ratio, its motion
// along world Y satisfies x'' = -(E/6)x = -64x.
function prepare(extension) {
    mesh.reset();
    assert.equal(mesh.corotated(), false);
    const ids = reference.map((p, i) => mesh.addNode(p, i !== 1));
    mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
    mesh.setPositions(reference.map(([x, y, z], i) =>
        [i, i === 1 ? tip(extension) : [3 - y, 4 + x, 5 + z]]));
    mesh.setCorotated(true);
    assert.equal(mesh.corotated(), true);
}

function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-12,
        `component ${i}: ${actual[i]} vs ${x}`));
}

const snapshot = () => [mesh.time, mesh.corotated(), ...reference.map((_, i) =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function rejected(operation) {
    const before = snapshot();
    assert.throws(operation, RangeError);
    assert.deepEqual(snapshot(), before);
}

prepare(0);
for (const bad of [0, 1, null, "false", {}, undefined]) {
    rejected(() => mesh.setCorotated(bad));
}
mesh.step(dt);
near(mesh.node(1).velocity, [0, 0, 0]);
near(mesh.node(1).position, tip(0));
// Linear strain sees the same rotation as compression along X and Y.
mesh.setCorotated(false);
assert.equal(mesh.corotated(), false);
mesh.step(dt);
near(mesh.node(1).velocity, [64 * dt, 0, 0]);
assert.equal(mesh.time, 2 * dt);

// Closed-form one-step polynomials of the four methods for this oscillator.
const z2 = 64 * dt ** 2;
const c = 1 - z2 / 2 + z2 ** 2 / 24, s = dt * (1 - z2 / 6);
const dv = -64 * q * dt;
const expected = {
    explicit: [q + dt * (v + dv), v + dv],
    euler: [q + dt * v, v + dv],
    heun: [q + dt * (v + dv / 2), v + dv - z2 * v / 2],
    rk4: [c * q + s * v, c * v - 64 * s * q],
};
for (const method of methods) {
    prepare(q);
    // ChElementTetraCorot_4 negates the reflection of an element that a
    // step turns inside out, so only an overflowing step is rejected.
    mesh.setVelocity(1, [0, -1e300, 0]);
    rejected(() => mesh.step(dt, method));
    mesh.setVelocity(1, [0, v, 0]);
    mesh.step(dt, method);
    const [x, speed] = expected[method];
    assert.equal(mesh.time, dt);
    near(mesh.node(1).position, tip(x));
    near(mesh.node(1).velocity, [0, speed, 0]);
    near(mesh.tetraCorotated(0).forces[1], [0, -64 * x, 0]);
}

// A plane moving at overflowing speed spoils an otherwise valid prediction
// during projection; one at -32 m/s inverts the element, which
// ChElementTetraCorot_4 accepts. A collapsed start (the tip on node 0) is
// rejected. A stationary plane on the opposite side balances the 8 N
// restoring force.
prepare(q);
const plane = { node: 1, normal: [0, 1, 0], offset: 5 + q, friction: 0 };
const project = contact => mesh.stepProjectedContacts(dt, [], [contact]);
rejected(() => project({ ...plane, normal: [0, -1, 0], offset: -plane.offset,
    velocity: [0, -1e200, 0] }));
mesh.setPosition(1, tip(-1));
rejected(() => mesh.step(dt));
rejected(() => project(plane));
mesh.setPosition(1, tip(q));
const [reaction] = project(plane);
near(reaction, [0, 8, 0]);
near(mesh.node(1).position, tip(q));
near(mesh.node(1).velocity, [0, 0, 0]);
assert.equal(mesh.time, dt);
