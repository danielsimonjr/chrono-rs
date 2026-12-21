// Compare ChQuaternion and ChFrameMoving rates in parent and local axes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createQuaternionRates } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rates = await createQuaternionRates(module);
const csv = await readFile(new URL("core-quaternion.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 36);
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, `${v} vs ${expected[i]}`));
}
for (const row of rows) {
    assert.equal(row.length, 43);
    const q = row.slice(1, 5), dt = row.slice(11, 15), dt2 = row.slice(15, 19);
    const convert = row[0] === 1 ? rates.fromLocal : rates.fromParent;
    const direct = convert(new Float64Array(q), row.slice(5, 8), row.slice(8, 11));
    for (const state of [direct, rates.fromDerivatives(q, dt, dt2)]) {
        assert.deepEqual(state.rotation, q);
        near([...state.dt, ...state.dt2, ...state.parent.velocity, ...state.parent.acceleration,
            ...state.local.velocity, ...state.local.acceleration], row.slice(11, 31));
    }
    near(rates.rotationFromImaginary(q.slice(1)), row.slice(31, 35));
    const recover = () => rates.fromImaginary(q, dt.slice(1), dt2.slice(1));
    if (q[0] === 0) {
        assert.throws(recover, RangeError);
    } else {
        const state = recover();
        near([...state.dt, ...state.dt2], row.slice(35));
    }
}
const q = [1, 0, 0, 0], zero = [0, 0, 0, 0], v = [0, 0, 0];
for (const invalid of [
    () => rates.fromLocal(zero, v, v), () => rates.fromParent([1, 0, 0], v, v),
    () => rates.fromLocal(q, v, [1, NaN, 0]), () => rates.fromParent(q, [1e300, 0, 0], v),
    () => rates.fromDerivatives(q, q, zero), () => rates.fromDerivatives(q, [0, 1, 0, 0], zero),
    () => rates.rotationFromImaginary([1, 1, 0]), () => rates.fromImaginary(q, zero, v),
]) assert.throws(invalid, RangeError);
console.log("ChQuaternion and ChFrameMoving: 36 angular motions and validation passed");
