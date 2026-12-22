// Equilibrium under axial and transverse loads on a rotated tetrahedron.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const mesh = await createMesh(module);
const dt = 1 / 16, zero = [0, 0, 0], supportSpeed = [1, 2, 3];
const reference = [zero, [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const rotated = reference.map(([x, y, z]) => [3 - y, 4 + x, 5 + z]);
const snapshot = () => [mesh.time, mesh.corotated(), ...reference.map((_, i) =>
    [mesh.node(i), mesh.referencePosition(i), mesh.isFixed(i)])];
function reject(...args) {
    const before = snapshot();
    assert.throws(() => mesh.solveStaticNonlinear(...args), RangeError);
    assert.deepEqual(snapshot(), before);
}
function near(actual, expected) {
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-10,
        `component ${i}: ${actual[i]} vs ${x}`));
}
function equilibrium(tip, load, mode) {
    assert.equal(mesh.time, dt);
    assert.equal(mesh.corotated(), mode);
    for (const [i, p] of rotated.entries()) {
        assert.equal(mesh.isFixed(i), i !== 1);
        assert.deepEqual(mesh.referencePosition(i), reference[i]);
        assert.deepEqual(mesh.node(i).velocity, i === 0 ? supportSpeed : zero);
        near(mesh.node(i).position, i === 1 ? tip : p);
    }
    near(mesh.tetraCorotated(0).forces[1], load.map(x => -x));
}

for (const mode of [false, true]) {
    mesh.reset();
    const ids = reference.map(p => mesh.addNode(p));
    mesh.addTetra(ids, { density: 24, young: 384, poisson: 0 });
    mesh.step(dt);
    mesh.setCorotated(mode);
    mesh.setPositions(rotated.map((p, i) => [i, p]));
    mesh.setTetraDamping(0, { alpha: 2, beta: 0 });
    mesh.setVelocity(0, supportSpeed);
    mesh.setVelocity(1, [2, 3, 4]);
    for (const id of [0, 2, 3]) mesh.setFixedPreservingVelocity(id, true);
    const axial = [0, 8, 0];
    mesh.setLoad(1, axial);
    for (const n of [-1, 0, 0.5, 2 ** 31, 2 ** 32 + 1, NaN, Infinity, "50", null]) reject(n);
    for (const tol of [-1, 0, NaN, Infinity, "1e-8", null]) reject(50, tol);

    // The local X stiffness is E/6 = 64 N/m. Axial loading along world
    // Y gives exactly 1/8 m extension, even if dynamics use linear strain.
    assert.equal(mesh.solveStaticNonlinear(1), 1);
    equilibrium([3, 5.125, 5], axial, mode);
    mesh.setVelocity(1, [1, -2, 3]);
    assert.equal(mesh.solveStaticNonlinear(), 0);
    equilibrium([3, 5.125, 5], axial, mode);

    // Manufacture a simple shear of the local X tip by t along local Y.
    // Its polar rotation has tan(angle) = t/2. Multiply the first stress
    // column by the volume, then rotate by that angle and the quarter turn.
    const t = 0.25, c = 2 / Math.hypot(2, t), s = c * t / 2;
    const normal = 64 * (c + s * t - 1), shear = 32 * c * t;
    const transverse = [-s * normal - c * shear, c * normal - s * shear, 0];
    mesh.setLoad(1, transverse);
    mesh.setVelocity(1, [4, 5, 6]);
    reject(1, 1e-11);
    const count = mesh.solveStaticNonlinear(50, 1e-11);
    assert.ok(Number.isInteger(count) && count > 1 && count <= 50);
    equilibrium([3 - t, 5, 5], transverse, mode);
    assert.equal(mesh.solveStaticNonlinear(), 0);

    // A mirrored start is accepted, as ChElementTetraCorot_4 negates the
    // reflection; an overflowing start is rejected.
    mesh.setPosition(1, [3, 1e300, 5]);
    mesh.setVelocity(1, [1, 2, 3]);
    reject();
}
