// Check quaternion coefficient and rotation operations directly against ChQuaternion.h.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createQuaternionOps, createQuaternionRates } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createQuaternionOps(module);
const rates = await createQuaternionRates(module);
const csv = await readFile(new URL("core-quaternion-ops.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 130);
    const q = Float64Array.from(row.slice(0, 4)), p = row.slice(4, 8);
    const v = row.slice(8, 11), axis = row.slice(11, 14);
    const [angle, speed, accel, scale] = row.slice(14, 18);
    const { equal, less, lessEqual, greater, greaterEqual } = m.compare(q, p);
    const extracted = m.angleAxis(q);
    const rate = rates.fromAngleAxis(q, axis, speed, accel);
    const actual = [
        m.negate(q), m.add(q, p), m.subtract(q, p), m.multiply(q, p), m.followedBy(q, p),
        m.componentDiv(q, p), m.scale(p, scale), m.divide(p, scale), m.dot(q, p),
        m.norm(p), m.normSquared(p), m.normInf(p), m.normalized(p), m.conjugate(p), m.inverse(p),
        [equal, less, lessEqual, greater, greaterEqual, m.equalsWithin(q, p, 0.5)].map(Number),
        m.rotate(q, v), m.rotateBack(q, v), m.axes(q), m.fromRotationVector(v), m.rotationVector(q),
        m.fromAngleAxis(angle, axis), extracted.angle, extracted.axis,
        m.fromCardanXYZ(v), m.cardanXYZ(q), m.fromCardanZYX(v), m.cardanZYX(q),
        rate.dt, rate.dt2, rate.parent.velocity, rate.local.velocity,
    ].flat(2);
    assert.equal(actual.length, row.length - 18);
    actual.forEach((x, j) => assert.ok(Math.abs(x - row[j + 18]) < 1e-13,
        "case " + i + " output " + j + " = " + x + " vs " + row[j + 18]));
}

const unit = [1, 0, 0, 0], zero = [0, 0, 0, 0], x = [1, 0, 0];
assert.deepEqual(m.normalized(zero), unit);
assert.deepEqual(m.angleAxis(m.negate(unit)), { angle: 0, axis: x });
assert.equal(m.equalsWithin(unit, zero, 1), false);
assert.equal(m.equalsWithin(unit, unit, 0), false);
const long = m.fromAngleAxis(5, x);
assert.ok(m.angleAxis(long).angle < 0);
assert.ok(Math.abs(m.rotationVector(long)[0] - 5) < 1e-14);
for (const factor of [1e-280, 1e280]) {
    const q = m.scale([0.5, -0.25, 1, 2], factor);
    assert.ok(m.equalsWithin(m.multiply(q, m.inverse(q)), unit, 1e-15));
}
for (const invalid of [
    () => m.norm(null), () => m.negate(x), () => m.add(unit, [1, 2, NaN, 4]),
    () => m.scale(unit, "2"), () => m.divide(unit, 0), () => m.componentDiv(unit, unit),
    () => m.inverse(zero), () => m.equalsWithin(unit, unit, -1), () => m.angleAxis(zero),
    () => m.fromAngleAxis(0, [0, 0, 0]), () => m.fromRotationVector([Number.MAX_VALUE, 0, 0]),
    () => m.fromCardanXYZ([0, 1, Infinity]), () => m.cardanZYX([2, 0, 0, 0]),
    () => m.rotate(zero, x), () => m.rotateBack(unit, []), () => m.axes(zero),
    () => rates.fromAngleAxis(unit, [2, 0, 0], 1, 1), () => rates.fromAngleAxis(unit, x, 0, NaN),
]) assert.throws(invalid, RangeError);

const { exports: wasm } = await WebAssembly.instantiate(module);
const start = wasm.mesh_values(4);
new Float64Array(wasm.memory.buffer, start, 4).set(zero);
for (const mode of [1, 4, 5, 6, 14, 15, 16, 20, 21, 23, 24, 25, 26, 99]) {
    assert.equal(wasm.quaternion_op(mode), 0);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, start, 4)), zero);
}
assert.equal(wasm.quaternion_rate(5), 0);
assert.equal(wasm.quaternion_op(12), 4);

const constants = await readFile(new URL("core-quaternion-constants.csv", import.meta.url), "utf8");
assert.deepEqual(Object.values(m.constants), constants.trim().split("\n").map(line => line.split(",").map(Number)));
assert.throws(() => { m.constants.ROTATE_X_TO_Z[0] = 1; }, TypeError);
