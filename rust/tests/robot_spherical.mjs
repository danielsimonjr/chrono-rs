// IndustrialKinematics6dofSpherical with demo and calibrated base frames.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphericalArm } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("robot-spherical.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 18);
const lengths = [0.18, 0.25, 0.317, 0.258];
const verticalAngles = [0, Math.PI / 2];
const zero = [0, 0, 0, 0, 0, 0];
const pose = (row, i) => ({ position: row.slice(i, i + 3), rotation: row.slice(i + 3, i + 7) });
const fields = frame => [...frame.position, ...frame.rotation];
const initial = id => Array.from({ length: 7 }, (_, i) => pose(rows[9 * id], 8 + 7 * i));
function near(actual, expected, tolerance = 1e-12) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < tolerance,
        "component " + i + " = " + x + " vs " + expected[i]));
}

// The C++ rows at zero motor angles provide the absolute startup poses.
const frames = initial(0);
const arms = [
    await createSphericalArm(module, { frames, verticalAngles }),
    await createSphericalArm(module, {
        frames: initial(1), verticalAngles: [0.125, Math.PI / 2 - 0.25], lengths: new Float64Array(lengths),
    }),
];
const right = [];
for (const arm of arms) {
    right.push(await createSphericalArm(module, {
        frames: arm.absoluteFrames(), verticalAngles: right.length ? [0.125, Math.PI / 2 - 0.25] : verticalAngles,
        lengths: arm.lengths() }));
    arm.setCompiledQuirks(true);
}
for (const [i, row] of rows.entries()) {
    const [setup, id] = row;
    assert.deepEqual([setup, id, row.length], [Math.floor(i / 9), i % 9, 77]);
    const arm = arms[setup];
    const q = Float64Array.from(row.slice(2, 8));
    for (let link = 0; link <= 6; link++) {
        near(fields(arm.link(q, link)), row.slice(8 + 7 * link, 15 + 7 * link));
    }
    assert.deepEqual(arm.forward(q), arm.link(q, 6));
    const inverse = arm.inverse(pose(row, 57));
    near(inverse, row.slice(64, 70), 1e-11);
    const reconstructed = fields(arm.forward(inverse));
    near(reconstructed, row.slice(70), 1e-11);
    if (id === 5) { // Chrono's negative wrist lock branch changes orientation.
        assert.deepEqual(inverse.slice(4), [-Math.PI / 2, 0]);
        assert.ok(reconstructed.slice(3).some((x, k) => Math.abs(x - row[60 + k]) > 0.5));
        // The default keeps it (IndustrialKinematics6dofSpherical.cpp:146).
        const q5 = right[setup].inverse(pose(row, 57));
        assert.deepEqual(q5.slice(4), [-Math.PI / 2, 0]);
        const reached = fields(right[setup].forward(q5));
        const sign = Math.sign(reached.slice(3).reduce((sum, x, k) => sum + x * row[60 + k], 0));
        near([...reached.slice(0, 3), ...reached.slice(3).map(x => sign * x)], row.slice(57, 64), 1e-11);
    } else if (id === 6) {
        assert.deepEqual(inverse.slice(4), [Math.PI / 2, 0]);
    } else if (id === 8) {
        assert.ok(Math.abs(reconstructed[0] - row[57]) > 2); // Clamped target.
    } else {
        near(reconstructed, row.slice(57, 64), 1e-11);
    }
}
for (const [setup, arm] of arms.entries()) {
    near(arm.lengths(), lengths);
    near(arm.absoluteFrames().flatMap(fields), initial(setup).flatMap(fields));
    const relative = arm.relativeFrames();
    assert.equal(relative.length, 7);
    near(fields(relative[0]), fields(arm.link(zero, 0)));
    near(relative[3].position, [0, 0, 0]);
    near(fields(relative[6]), [0, 0, lengths[3], 1, 0, 0, 0]);
    relative[6].position.fill(42);
    near(arm.relativeFrames()[6].position, [0, 0, lengths[3]]);
}
const arm = arms[0];
for (const invalid of [null, {}, { frames }, { frames, verticalAngles: [0] },
    { frames: frames.slice(1), verticalAngles }, { frames, verticalAngles, extra: 1 },
    { frames, verticalAngles, lengths: [0, 1, 0, 1] }, { frames, verticalAngles, lengths: [1, 2, 3] },
    { frames, verticalAngles, lengths: [-1, 1, 1, 1] }, { frames, verticalAngles: [NaN, 0] }]) {
    await assert.rejects(createSphericalArm(module, invalid), RangeError);
}
for (const bad of [null, {}, { ...frames[0], rotation: [0, 0, 0, 0] },
    { ...frames[0], position: [0, 0, Infinity] }]) {
    await assert.rejects(createSphericalArm(module, { frames: [bad, ...frames.slice(1)], verticalAngles }), RangeError);
    assert.throws(() => arm.inverse(bad), RangeError);
}
for (const bad of [-1, 1.5, 7, 2 ** 32]) assert.throws(() => arm.link(zero, bad), RangeError);
for (const bad of [undefined, [], zero.slice(1), [...zero, 0], [...zero.slice(1), NaN]]) {
    assert.throws(() => arm.forward(bad), RangeError);
}
frames[6].position.fill(42);
near(fields(arm.forward(zero)), fields(initial(0)[6]));

// Failed raw setup preserves the previous arm.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.spherical_arm_link(0), 0);
function input(values) {
    const address = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer, address, values.length).set(values);
}
input([...initial(0).flatMap(fields), ...verticalAngles]);
assert.equal(wasm.spherical_arm_new(), 1);
input(Array(52).fill(0));
assert.equal(wasm.spherical_arm_new(), 0);
input(zero);
assert.equal(wasm.spherical_arm_inverse(), 0);
assert.equal(wasm.spherical_arm_link(7), 0);
assert.equal(wasm.spherical_arm_frames(2), 0);
assert.equal(wasm.spherical_arm_link(6), 7);
near(Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 7)), fields(initial(0)[6]));
