// ChRotation.cpp free functions, including the scalar cutoff and the two
// 1/h finite-difference stencils at rotations with either quaternion sign.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRotation } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const api = await createRotation(module);
const csv = await readFile(new URL("core-rotation-rates.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 16);
let peak = 0, ratePeak = 0;
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 119);
    assert.equal(row[0], i);
    const q = row.slice(1, 5), angle = row[5], axis = row.slice(6, 9), speed = row[9], acceleration = row[10];
    const start = row.slice(11, 14), end = row.slice(14, 17), rates = row.slice(17, 20);
    const pair = api.angleAxisFromQuat(q);
    const dt = api.quatDtFromAngleAxis(q, speed, axis);
    const spin = api.quatDtFromAngleAxis(q, speed, [0, 1, 0]);
    const output = [
        pair.angle, ...pair.axis, ...api.quatFromAngleAxis(angle, axis), ...dt,
        ...api.quatDt2FromAngleAxis(acceleration, axis, q, dt),
        ...api.quatDt2FromAngleAxis(acceleration, axis, q, spin),
        ...api.quatFromAngleX(angle), ...api.quatFromAngleY(angle), ...api.quatFromAngleZ(angle),
        ...api.rotVecFromQuat(q), ...api.quatFromRotVec(rates), ...api.quatFromVec2Vec(start, end),
    ];
    if (row[63]) {
        output.push(1, ...api.rodriguesFromQuat(q),
            ...api.quatDtFromRodrigues(rates, q), ...api.quatDt2FromRodrigues(rates, q));
    } else {
        assert.equal(i, 2);
        assert.throws(() => api.rodriguesFromQuat(q), RangeError);
        assert.throws(() => api.quatDtFromRodrigues(rates, q), RangeError);
        assert.throws(() => api.quatDt2FromRodrigues(rates, q), RangeError);
        output.push(...Array(12).fill(0));
    }
    for (const seq of ["ZXZ", "ZXY", "ZYX", "XYZ"]) {
        output.push(...api.anglesFromQuat(seq, q),
            ...api.quatDtFromAngles(seq, rates, q), ...api.quatDt2FromAngles(seq, rates, q));
    }
    assert.equal(output.length, 99);
    output.forEach((v, index) => {
        const j = index + 20, derivative = j >= 64 && (j - 64) % 11 >= 3;
        const error = Math.abs(v - row[j]);
        if (derivative) ratePeak = Math.max(ratePeak, error);
        else peak = Math.max(peak, error);
        assert.ok(error < (derivative ? 1e-10 : 1e-12), `row ${i} column ${j}: ${v} vs ${row[j]}`);
    });
}

const q = [1, 0, 0, 0], x = [1, 0, 0], zero = [0, 0, 0];
assert.equal(api.quatDtFromAngleAxis(q, 1e200, x)[1], 5e199);
assert.equal(api.quatDt2FromAngleAxis(1e200, x, q, [0, 0, 0, 0])[1], 5e199);
assert.deepEqual(api.angleAxisFromQuat([-1, 0, 0, 0]), { angle: 0, axis: x });
assert.ok(api.angleAxisFromQuat([-.5, -.5, .5, .5]).angle > Math.PI);
// A negative identity round trips to +identity through principal angles.
// Chrono uses the input sign in both subtractions.
assert.equal(api.quatDtFromAngles("ZXZ", zero, [-1, 0, 0, 0])[0], 20000);
assert.equal(api.quatDt2FromRodrigues(zero, [-1, 0, 0, 0])[0], 40000);
assert.deepEqual(api.quatFromVec2Vec(new Float64Array(x), [2, 0, 0]), q);
for (const bad of [null, zero, [0, 0, 0, 0], [2, 0, 0, 0], [1, NaN, 0, 0]]) {
    assert.throws(() => api.angleAxisFromQuat(bad), RangeError);
    assert.throws(() => api.quatDtFromAngles("ZXY", x, bad), RangeError);
}
for (const bad of [zero, [0, 2, 0], [Infinity, 0, 0]]) {
    assert.throws(() => api.quatFromAngleAxis(1, bad), RangeError);
    assert.throws(() => api.quatDtFromAngleAxis(q, 1, bad), RangeError);
}
assert.throws(() => api.quatFromVec2Vec(x, zero), RangeError);
assert.throws(() => api.quatDt2FromAngleAxis(1, x, q, q), RangeError);
assert.throws(() => api.quatDtFromAngles("XYX", x, q), RangeError);
assert.throws(() => api.quatDt2FromRodrigues([NaN, 0, 0], q), RangeError);
const { exports: raw } = await WebAssembly.instantiate(module);
const ptr = raw.mesh_values(7) >>> 0;
const data = new Float64Array(raw.memory.buffer, ptr, 7);
data.set([...x, ...q]);
assert.equal(raw.rotation_operation(8, 6), -1);
assert.equal(raw.rotation_operation(7, 0), -1);
assert.equal(raw.rotation_operation(6, 0), -1);
assert.deepEqual(Array.from(data), [...x, ...q]);
console.log(`ChRotation errors: conversions ${peak}, finite differences ${ratePeak}`);
