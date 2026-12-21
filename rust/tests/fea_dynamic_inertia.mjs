// Signed off-diagonal entries for body-local inertia in a coupled XYZ step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const zero = [0, 0, 0], dt = 1 / 8, s = Math.SQRT1_2;
const diagonal = { position: zero, mass: 2, inertia: [4, 5, 6] };
const tensor = { ...diagonal, rotation: [s, 0, 0, s], inertiaXY: [0.5, -0.75, 0.25] };
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-12,
        `component ${i}: ${actual[i]} vs ${x}`));
}
function momentum([x, y, z]) {
    return [4 * x + 0.5 * y - 0.75 * z,
        0.5 * x + 5 * y + 0.25 * z,
        -0.75 * x + 0.25 * y + 6 * z];
}

const spin = [2, -1, 0.5];
const bodies = [
    { ...diagonal, angularVelocity: spin },
    { ...tensor, angularVelocity: spin },
    { ...diagonal, angularVelocity: spin, inertiaXY: zero },
    { ...tensor, inertiaXY: new Float64Array(tensor.inertiaXY), torque: [-20.5, 11.5, -12.5] },
];
const original = structuredClone(bodies);
const { states, forces } = mesh.stepChronoBodies(dt, bodies, []);
assert.deepEqual(bodies, original);
assert.deepEqual(states[0], states[2]);
assert.deepEqual(forces, []);
assert.equal(mesh.time, dt);

// Free rotation in the incoming body frame gives H1 = H0 - dt (w0 x H0).
// Here H0 = [7.125,-3.875,1.25] and the gyroscopic term is [11,17,-10]/16.
near(momentum(states[1].angularVelocity), [7.0390625, -4.0078125, 1.328125]);
// The world torque maps to [11.5,20.5,-12.5] locally. From rest the
// angular impulse gives [1/4,1/2,-1/4] rad/s and a right quaternion update.
const omega = [0.25, 0.5, -0.25];
near(states[3].angularVelocity, omega);
const angle = Math.hypot(...omega) * dt;
const c = Math.cos(angle / 2), k = Math.sin(angle / 2) / Math.hypot(...omega);
near(states[3].rotation, [s * (c + k / 4), -s * k / 4, s * 3 * k / 4, s * (c - k / 4)]);

// Reject invalid tensors on the second body without advancing the first
// body's attached node, losing its load, or changing the caller's data.
mesh.reset();
const node = mesh.addNode(zero, false, 2);
mesh.setLoad(node, [4, 0, 0]);
const links = [{ body: 0, node, position: zero }];
for (const inertiaXY of [
    null, 0, [], [1, 2], [0, 0, 0, 0], [NaN, 0, 0], [0, Infinity, 0], [0, 0, "0"],
    [1, 0, 0], [0, -1, 0], [0, 0, 2],
    [0.5, 0.5, -0.5], // singular despite positive 2x2 principal minors
    [0.75, 0.75, -0.75], // negative determinant
    [2, 2, 2], // positive determinant but two negative eigenvalues
]) {
    const input = [tensor, { ...diagonal, inertia: [1, 1, 1], inertiaXY }];
    const before = structuredClone([input, links, mesh.node(node), mesh.time]);
    assert.throws(() => mesh.stepChronoBodies(dt, input, links), RangeError);
    assert.deepEqual([input, links, mesh.node(node), mesh.time], before);
}
const retry = mesh.stepChronoBodies(dt, [tensor, diagonal], links);
near(mesh.node(node).velocity, [dt, 0, 0]);
near(retry.states[0].velocity, [dt, 0, 0]);
near(retry.forces[0], [-2, 0, 0]);
assert.equal(mesh.time, dt);
