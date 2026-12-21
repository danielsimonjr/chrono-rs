// Momentum balance for rigid bodies sharing XYZ nodes in a linearized Euler step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const gravity = [0, 0, -2], dt = 1 / 8, zero = [0, 0, 0], identity = [1, 0, 0, 0];
const mesh = await createMesh(module, gravity);
const aroundZ = angle => [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
const quarter = aroundZ(Math.PI / 2);
const primary = { position: [1, -2, 3], mass: 2, inertia: [2, 4, 8] };
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-11,
        `component ${i}: ${actual[i]} vs ${x}`));
}

// Free flight needs no mesh nodes. World Y torque accelerates the local
// X spin by 4 rad/s², so the increment is a right multiplication by qX.
const flight = [{
    ...primary, velocity: [-0.5, 1, 0.25], rotation: quarter, angularVelocity: [1, 0, 0],
    force: [4, -8, 12], torque: [0, 8, 0],
}, { position: zero, mass: 3, inertia: [1, 1, 1] }];
const initial = structuredClone(flight);
const airborne = mesh.stepChronoBodies(dt, flight, []);
assert.deepEqual(flight, initial);
assert.equal(airborne.states.length, 2);
assert.deepEqual(airborne.forces, []);
const [spinning, falling] = airborne.states;
near(spinning.velocity, [-0.25, 0.5, 0.75]);
near(spinning.position, [0.96875, -1.9375, 3.09375]);
near(spinning.angularVelocity, [1.5, 0, 0]);
const c = Math.cos(1.5 * dt / 2) * Math.SQRT1_2, s = Math.sin(1.5 * dt / 2) * Math.SQRT1_2;
near(spinning.rotation, [c, s, s, c]);
near(falling.velocity, [0, 0, -0.25]);
near(falling.position, [0, 0, -1 / 32]);
near(falling.rotation, identity);
near(falling.angularVelocity, zero);
assert.equal(mesh.time, dt);

mesh.reset(gravity);
const node = mesh.addNode(primary.position, false, 1);
mesh.setVelocity(node, [1, 0, 2]);
mesh.setLoad(node, [0, 3, 3]);
const bodies = [
    { ...primary, velocity: [1, 0, -1], force: [4, 0, -4] },
    { ...primary, mass: 3, velocity: [0, 1, 1], force: [2, -3, 1],
        rotation: quarter, angularVelocity: [0, 0, 2] },
];
const links = [{ node, body: 1, position: zero }, { node, body: 0, position: zero }];
function reject(step, input, constraints) {
    const before = [mesh.time, mesh.node(node)], original = structuredClone([input, constraints]);
    assert.throws(() => mesh.stepChronoBodies(step, input, constraints), RangeError);
    assert.deepEqual([mesh.time, mesh.node(node)], before);
    assert.deepEqual([input, constraints], original);
}
reject(dt, [], []);
for (const bad of [0, -dt, Infinity, NaN, "0.125"]) reject(bad, bodies, links);
for (const bad of [
    { inertia: undefined }, { inertia: [1, 2] }, { inertia: [0, 1, 1] },
    { inertia: [2, -1, 1] }, { inertia: [1, 2, Infinity] }, { mass: 0 },
    { position: undefined }, { rotation: [0, 0, 0, 0] }, { velocity: [0, NaN, 0] },
    { angularVelocity: [0, 0] }, { force: [null, 0, 0] }, { torque: [1, 2, Infinity] }, { extra: 1 },
]) reject(dt, [bodies[0], { ...bodies[1], ...bad }], links);
for (const bad of [
    { body: undefined }, { body: 0.5 }, { body: 2 }, { node: 1 }, { node: -1 },
    { axes: [false, false, false] }, { axes: [0, 1, 0] }, { rotation: [0, 0, 0, 0] },
]) reject(dt, bodies, [{ ...links[0], ...bad }, links[1]]);
reject(dt, bodies, [links[0], links[0]]);

// Total momentum starts at [3,3,3]. The net load is [6,0,-12] N on 6 kg.
// Each force on the node is the corresponding body's applied force minus
// its momentum change per second, in link order and in the incoming frame.
const saved = structuredClone([bodies, links]);
const result = mesh.stepChronoBodies(dt, bodies, links);
assert.deepEqual([bodies, links], saved);
assert.equal(result.states.length, 2);
assert.equal(result.forces.length, 2);
near(result.forces[0], [-13, 9, 13]);
near(result.forces[1], [10, -8, -28]);
for (const state of [mesh.node(node), ...result.states]) {
    near(state.velocity, [0.625, 0.5, 0.25]);
    near(state.position, [1.078125, -1.9375, 3.03125]);
}
near(result.states[0].rotation, identity);
near(result.states[1].rotation, aroundZ(Math.PI / 2 + 2 * dt));
near(result.states[1].angularVelocity, [0, 0, 2]);
assert.equal(mesh.time, dt);

// Only local X (incoming world Y) is locked. The 3:1 mass ratio assigns
// three quarters of each clamped closing speed to the node. Its lever arm
// is parallel to the reaction, so the body's spin does not change.
for (const gap of [-1, -dt / 4, dt / 4, 1]) {
    mesh.reset();
    mesh.addNode([0, gap, 0], false, 1);
    const rotor = { position: zero, mass: 3, inertia: [1, 1, 1],
        rotation: quarter, angularVelocity: [0, 0, 2] };
    const guide = { node: 0, body: 0, position: zero, axes: [true, false, false] };
    const { states: [body], forces: [force] } = mesh.stepChronoBodies(dt, [rotor], [guide]);
    const speed = Math.max(-0.6, Math.min(0.6, gap / dt));
    near(mesh.node(0).velocity, [0, -0.75 * speed, 0]);
    near(body.velocity, [0, 0.25 * speed, 0]);
    near(body.rotation, aroundZ(Math.PI / 2 + 2 * dt));
    near(force, [0, -0.75 * speed / dt, 0]);
}

// A trial that collapses an attached bar must reject the entire step.
// M + dt² K = 2, so -16 m/s becomes -8 m/s and closes the 1 m span.
mesh.reset();
mesh.addNode([1, 0, 0]);
mesh.addNode(zero, true);
mesh.addBar(0, 1, { area: 1, density: 2, young: 64 });
mesh.setVelocity(0, [-16, 0, 0]);
reject(dt, flight, []);
mesh.setVelocity(0, [-8, 0, 0]);
const retry = mesh.stepChronoBodies(dt, flight, []);
near(mesh.node(0).position, [0.5, 0, 0]);
near(retry.states[1].position, zero);
assert.equal(mesh.time, dt);
