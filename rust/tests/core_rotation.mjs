// ChRotation.cpp and ChMatrix33.h principal angles, signs and singularities.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRotation } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rotation = await createRotation(module);
const sequences = ["ZXZ", "ZXY", "ZYX", "XYZ"];
const csv = await readFile(new URL("core-rotation.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
function near(actual, expected, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-12,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}

assert.equal(rows.length, 40);
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 54);
    assert.equal(row[0], Math.floor(i / 10));
    const from = sequences[row[0]], angles = new Float64Array(row.slice(1, 4));
    const q = rotation.quatFromAngles(from, angles);
    const r = rotation.rodriguesFromAngles(from, angles);
    near(q, row.slice(4, 8), i);
    near(r, row.slice(8, 11), i);
    near(rotation.rodriguesFromQuat(q), row.slice(11, 14), i);
    near(rotation.quatFromRodrigues(r), row.slice(14, 18), i);
    for (const [j, to] of sequences.entries()) {
        const k = 18 + 9 * j;
        near(rotation.convertAngles(from, angles, to), row.slice(k, k + 3), i);
        near(rotation.anglesFromQuat(to, q), row.slice(k + 3, k + 6), i);
        near(rotation.anglesFromRodrigues(to, r), row.slice(k + 6, k + 9), i);
    }
}
assert.deepEqual(rotation.convertAngles("ZXZ", [0, 0, 1], "ZXZ"), [0, 0, 0]);
assert.deepEqual(rotation.quatFromRodrigues([-1, -1, -1]), [0.5, -0.5, -0.5, -0.5]);
for (const seq of [null, 0, "xyz", "YZX", ""]) {
    assert.throws(() => rotation.quatFromAngles(seq, [0, 0, 0]), RangeError);
    assert.throws(() => rotation.convertAngles("ZYX", [0, 0, 0], seq), RangeError);
}
for (const q of [null, [1, 0, 0], [0, 0, 0, 0], [0, 2, 0, 0], [1, NaN, 0, 0]]) {
    assert.throws(() => rotation.anglesFromQuat("ZYX", q), RangeError);
    assert.throws(() => rotation.rodriguesFromQuat(q), RangeError);
}
for (const v of [[1], [1, 2, 3, 4], [1, 2, Infinity], [1, 2, "3"], null]) {
    assert.throws(() => rotation.quatFromRodrigues(v), RangeError);
    assert.throws(() => rotation.rodriguesFromAngles("XYZ", v), RangeError);
}
assert.throws(() => rotation.rodriguesFromQuat([0, 1, 0, 0]), RangeError);
assert.throws(() => rotation.quatFromRodrigues([Number.MAX_VALUE, 0, 0]), RangeError);
assert.deepEqual(rotation.quatFromAngles("ZXY", [0, 0, 0]), [1, 0, 0, 0]);

// A malformed raw request leaves the input available for a corrected call.
const { exports: wasm } = await WebAssembly.instantiate(module);
const offset = wasm.mesh_values(3);
new Float64Array(wasm.memory.buffer, offset, 3).set([0, 0, 1]);
for (const [from, to] of [[0, 1], [1, 6], [7, 0], [1, 1]]) {
    assert.equal(wasm.rotation_convert(from, to), -1);
}
assert.equal(wasm.rotation_convert(1, 0), 4);
near(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 4),
    [Math.SQRT1_2, 0, 0, Math.SQRT1_2], "Rodrigues retry");
