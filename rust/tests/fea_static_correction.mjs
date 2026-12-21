// Check the weighted RMS correction criterion independently of residual convergence.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const zero = [0, 0, 0], dt = 1 / 16;
const reference = [zero, [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const supportSpeed = [1, 2, 3];
// At the free X tip the initial stiffness block is diag(64,32,32).
function prepare(load, tipX = 1) {
    mesh.reset();
    const ids = reference.map(p => mesh.addNode(p));
    mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
    mesh.step(dt);
    mesh.setPositions(reference.map(([x, y, z], i) => [i, [tipX - 1 + x, y, z]]));
    mesh.setVelocity(0, supportSpeed);
    mesh.setVelocity(1, [4, 5, 6]);
    for (const i of [0, 2, 3]) mesh.setFixedPreservingVelocity(i, true);
    mesh.setLoad(1, load);
}
const snapshot = () => [mesh.time, ...reference.map((_, i) =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function reject(...args) {
    const before = snapshot();
    assert.throws(() => mesh.solveStaticCorrection(...args), RangeError);
    assert.deepEqual(snapshot(), before);
}
function solve(count, position, ...args) {
    assert.equal(mesh.solveStaticCorrection(...args), count);
    assert.deepEqual(mesh.node(1).position, position);
    assert.deepEqual(mesh.node(1).velocity, zero);
    assert.deepEqual(mesh.node(0).velocity, supportSpeed);
    assert.equal(mesh.time, dt);
}

prepare([8, 0, 0]);
for (const n of [0, -1, 0.5, 2 ** 31, 2 ** 32 + 1, NaN, Infinity, null, "20"]) reject(n);
for (const value of [-1, NaN, Infinity, null, "1e-4"]) {
    reject(20, value);
    reject(20, 0, value);
}
reject(20, 0, 0);
// The axial displacement 1/8 is exact in one solve, but the default
// tolerance requires a second, zero correction. Equilibrium still costs one.
reject(1);
solve(2, [1.125, 0, 0]);
assert.equal(mesh.solveStaticNonlinear(), 0);
mesh.setVelocity(1, [1, 2, 3]);
solve(1, [1.125, 0, 0]);

// With three free coordinates, WRMS = (1/8) / (sqrt(3) * absolute).
// These tolerances bracket the cutoff and distinguish it from a max norm
// or an RMS diluted by including the fixed supports.
prepare([8, 0, 0]);
reject(1, 0, 1 / 16);
solve(1, [1.125, 0, 0], 1, 0, 5 / 64);

// Each component changes by 1/8. Equality at WRMS = 1 fails the strict
// test. A looser tolerance accepts this same correction and applies it.
prepare([8, 4, 4]);
reject(1, 0, 1 / 8);
solve(1, [1.125, 0.125, 0.125], 1, 0, 0.126);

// Weights use the absolute post-correction world coordinate. The scale
// grows from 18/256 to 19/256, crossing (1/8)/sqrt(3).
prepare([-8, 0, 0], -2);
solve(1, [-2.125, 0, 0], 1, 1 / 32, 1 / 128);

// Near 2^50 a proposed +1/16 m correction rounds away in binary64.
// The norm measures the actual change in position, which is zero.
const far = 2 ** 50;
prepare([4, 0, 0], far);
solve(1, [far, 0, 0], 1, 0, 1e-8);
