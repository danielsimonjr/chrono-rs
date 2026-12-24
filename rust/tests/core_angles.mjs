// ChFunctionRotationABCFunctions and ChFunctionRotationAxis in radians.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createConstantJerk, createRotationAngles, createRotationAxis } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-angles.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const axis = new Float64Array([0.36, -0.48, 0.8]);
const laws = [];
for (const sequence of ["ZXZ", "ZXY", "ZYX", "XYZ"]) {
    laws.push(await createRotationAngles(module, {
        sequence,
        a: t => -0.125 + 0.875 * t,
        b: t => 0.625 * Math.sin(Math.PI * t + 0.125) - 0.25,
        c: t => 0.125 + 0.75 * t - 0.25 * t * t,
    }));
}
laws.push(await createRotationAxis(module, { angle: t => [-0.375 + 5.25 * t, 5.25, 0] }));
laws.push(await createRotationAxis(module, { axis, angle: t => [
    0.125 - 2 * t + 0.375 * t ** 2 + 0.25 * t ** 3,
    -2 + 0.75 * t + 0.75 * t ** 2, 0.75 + 1.5 * t, 1.5,
] }));
laws.push(await createRotationAxis(module, { axis, angle(t) {
    const w = 2 * Math.PI * 0.625, phase = w * t + 0.125;
    const y = 1.375 * Math.sin(phase);
    return new Float64Array([y - 0.25, 1.375 * w * Math.cos(phase), -w * w * y]);
} }));
laws.push(await createRotationAngles(module, { sequence: "ZXZ", a: t => -2.0943451023931953 - t }));
axis.fill(0); // Each law owns its input axis.

assert.equal(rows.length, laws.length * 12);
for (const [i, row] of rows.entries()) {
    const [id, t] = row;
    assert.deepEqual([id, row.length], [Math.floor(i / 12), 12]);
    const result = laws[id].evaluate(t);
    assert.deepEqual(result.rotation, laws[id].orientation(t));
    const actual = [...result.rotation, ...result.angularVelocity, ...result.angularAcceleration];
    assert.equal(actual.length, 10);
    actual.forEach((x, j) => {
        const tol = j < 4 || (id >= 4 && id <= 6) ? 1e-13 : j < 7 ? 1e-10 : 1e-6;
        assert.ok(Math.abs(x - row[j + 2]) < tol, `case ${id} at ${t}, field ${j}: ${x} vs ${row[j + 2]}`);
    });
}
for (const create of [createRotationAngles, createRotationAxis]) {
    const law = await create(module);
    const sample = law.evaluate(0.5);
    assert.equal(sample.rotation[0], 1);
    assert.equal(Math.hypot(...sample.rotation.slice(1)), 0);
    assert.equal(Math.hypot(...sample.angularVelocity, ...sample.angularAcceleration), 0);
    assert.throws(() => law.orientation(Infinity), RangeError);
    assert.throws(() => law.evaluate(NaN), RangeError);
    await assert.rejects(create(module, { typo: 1 }), RangeError);
}
for (const invalid of [{ a: 0 }, { b: [] }, { c: null }, { sequence: "YXZ" }]) {
    await assert.rejects(createRotationAngles(module, invalid), RangeError);
}
for (const bad of [[0, 0, 0], [0, 2, 0], [1, NaN, 0], [1, 0]]) {
    await assert.rejects(createRotationAxis(module, { axis: bad }), RangeError);
}
await assert.rejects(createRotationAxis(module, { angle: 0 }), RangeError);
for (const bad of [0, [0, 1], [0, 1, 2, 3, 4], [0, Infinity, 0], [NaN, 0, 0], [0, 0, "1"]]) {
    const law = await createRotationAxis(module, { angle: () => bad });
    assert.throws(() => law.evaluate(0), RangeError);
}
const limited = await createRotationAngles(module, { a: t => t < 0 ? NaN : t });
assert.throws(() => limited.evaluate(0), RangeError);
assert.equal(limited.orientation(0)[0], 1);
assert.ok(laws[7].evaluate(0).angularAcceleration[2] > 19999);

// Reject wrong widths and unsupported modes without replacing the raw input.
const { exports: wasm } = await WebAssembly.instantiate(module);
const pointer = wasm.mesh_values(6);
new Float64Array(wasm.memory.buffer, pointer, 6).set([0, 0, 1, 0, 2, 3]);
for (const [mode, rates] of [[5, 0], [2, 1], [0, 1], [1, 2]]) {
    assert.equal(wasm.rotation_law_sample(mode, rates), 0);
}
assert.equal(wasm.rotation_law_sample(1, 1), 10);

// Exercise the composed quarter turn in the user guide.
const turn = await createConstantJerk(module, { q0: 0, q1: Math.PI / 2, limits: [2, 4, 16] });
const drive = await createRotationAxis(module, { axis: [0, 0, 1], angle: t => turn.sample(t) });
const mid = drive.evaluate(turn.duration / 2);
assert.ok(Math.abs(mid.rotation[0] - Math.cos(Math.PI / 8)) < 1e-14);
assert.ok(Math.abs(mid.rotation[3] - Math.sin(Math.PI / 8)) < 1e-14);
assert.deepEqual(mid.angularVelocity, [0, 0, 2]);
assert.deepEqual(mid.angularAcceleration, [0, 0, 0]);
assert.deepEqual(drive.evaluate(turn.duration).angularVelocity, [0, 0, 0]);
