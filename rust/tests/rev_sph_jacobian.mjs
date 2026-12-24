// The constraint rows of ChLinkRevoluteSpherical through Wasm against the same compiled table as
// rust/tests/rev_sph_jacobian.rs (rev-sph-jacobian.csv), with the same declared tolerances: every value of the
// compiled rows 1e-12 absolute; the default plane row differs from the compiled one only in the rotation of body 1,
// which is within 1e-7 of a central difference of the plane violation. setCompiledQuirks({
// revoluteSphericalJacobian }) switches the row of a step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const COMPILED = 1e-12, DIFFERENCE = 1e-7;
const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("rev-sph-jacobian.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 5);
const rotate = ([w, x, y, z], [a, b, c]) => {
    // q v q*, as the Rust Quat::rotate.
    const t = [2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)];
    return [a + w * t[0] + (y * t[2] - z * t[1]), b + w * t[1] + (z * t[0] - x * t[2]),
        c + w * t[2] + (x * t[1] - y * t[0])];
};
const multiply = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
let worst = 0;
for (const [k, r] of rows.entries()) {
    const world = await createSystem(source);
    const a = world.addBody({ position: r.slice(1, 4) });
    world.setOrientation(a, r.slice(4, 8));
    const b = world.addBody({ position: r.slice(8, 11) });
    world.setOrientation(b, r.slice(11, 15));
    const frame = r.slice(18, 22), pivot = r.slice(15, 18);
    const x = rotate(frame, [1, 0, 0]);
    const joint = world.addRevoluteSpherical(a, b, pivot, rotate(frame, [0, 0, 1]),
        pivot.map((p, i) => p + r[22] * x[i]));
    world.setPosition(a, r.slice(23, 26));
    world.setOrientation(a, r.slice(26, 30));
    world.setPosition(b, r.slice(30, 33));
    world.setOrientation(b, r.slice(33, 37));
    const cpp = [r.slice(37, 50), r.slice(50, 63)];
    const compiled = world.revoluteSphericalRows(joint, true);
    const documented = world.revoluteSphericalRows(joint);
    for (let row = 0; row < 2; row++) {
        for (let j = 0; j < 13; j++) {
            const error = Math.abs(compiled[row][j] - cpp[row][j]);
            worst = Math.max(worst, error);
            assert.ok(error <= COMPILED, `case ${k} row ${row} entry ${j}: ${compiled[row][j]} ${cpp[row][j]}`);
            if (row === 1 && j >= 4 && j < 7) continue;
            assert.ok(Math.abs(documented[row][j] - cpp[row][j]) <= COMPILED, `case ${k} default ${row} ${j}`);
        }
    }
    const h = 1e-5, turned = r.slice(26, 30);
    for (let i = 0; i < 3; i++) {
        const plane = angle => {
            const axis = [0, 0, 0];
            axis[i] = Math.sin(angle / 2);
            world.setOrientation(a, multiply(turned, [Math.cos(angle / 2), ...axis]));
            return world.revoluteSphericalRows(joint)[1][0];
        };
        const slope = (plane(h) - plane(-h)) / (2 * h);
        assert.ok(Math.abs(documented[1][4 + i] - slope) <= DIFFERENCE, `case ${k} axis ${i}`);
    }
    world.setOrientation(a, turned);
    // The quirk changes the velocities of a step; an unknown option and another joint are refused.
    if (k === 1) {
        const velocity = async compiledRow => {
            const w = await createSystem(source, [0, 0, -9.81]);
            const p = w.addBody({ position: r.slice(1, 4) });
            w.setOrientation(p, r.slice(4, 8));
            const q = w.addBody({ position: r.slice(8, 11) });
            w.setOrientation(q, r.slice(11, 15));
            w.addRevoluteSpherical(p, q, pivot, rotate(frame, [0, 0, 1]), pivot.map((v, i) => v + r[22] * x[i]));
            w.setPosition(p, r.slice(23, 26));
            w.setOrientation(p, r.slice(26, 30));
            w.setPosition(q, r.slice(30, 33));
            w.setOrientation(q, r.slice(33, 37));
            w.setAngularVelocity(p, [0.3, -0.2, 0.5]);
            w.setCompiledQuirks({ revoluteSphericalJacobian: compiledRow });
            w.step(1e-3);
            return w.state(p).velocity;
        };
        const [documentedVelocity, compiledVelocity] = [await velocity(false), await velocity(true)];
        assert.ok(Math.hypot(...documentedVelocity.map((v, i) => v - compiledVelocity[i])) > 1e-6);
    }
    assert.throws(() => world.setCompiledQuirks({ revoluteSphericalJacobians: true }), RangeError);
    assert.throws(() => world.setCompiledQuirks({ revoluteSphericalJacobian: 1 }), RangeError);
    const other = world.addPrismatic(a, b, [0, 0, 0], [0, 0, 1]);
    assert.throws(() => world.revoluteSphericalRows(other), RangeError);
    assert.throws(() => world.revoluteSphericalRows(joint, 1), RangeError);
    assert.throws(() => world.revoluteSphericalRows(99), RangeError);
}
console.log("rev-sph jacobian: largest compiled error", worst.toPrecision(2));
