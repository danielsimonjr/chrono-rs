import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createIndustrialArm } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lengths = [0.18, 0.25, 0.317, 0.258];
const x = 0.25, y = -0.1875;
const base = {
    position: [0.125, -0.5, 1.25],
    rotation: [Math.cos(x) * Math.cos(y), Math.sin(x) * Math.cos(y),
        Math.cos(x) * Math.sin(y), Math.sin(x) * Math.sin(y)],
};
const arms = [];
for (const payload of [undefined, { mass: 2.75, offset: [-0.12, 0.08, 0.155], inertia: [0.04, 0.065, 0.085] }]) {
    arms.push(await createIndustrialArm(source, { lengths, payload }),
        await createIndustrialArm(source, { lengths, base, masses: [0.5, 0.75, 1, 1.25, 1.5, 1.75], payload }));
}
const rows = (await readFile(new URL("robot-reversal.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(rows.length, 132);

const amplitudes = [0.5, 0.25, -0.375, 0.625, 0.375, -0.5];
const rates = [1, 1, 2, 2, 1, 1].map(f => 2 * Math.PI * f);
for (const [index, line] of rows.entries()) {
    const row = line.split(",").map(Number);
    assert.equal(row.length, 44);
    const t = (index % 33) / 32;
    assert.equal(row[0], Math.floor(index / 33));
    assert.equal(row[1], t);
    const q = amplitudes.map((a, i) => a * Math.sin(rates[i] * t));
    const v = amplitudes.map((a, i) => a * rates[i] * Math.cos(rates[i] * t));
    const a = q.map((p, i) => -p * rates[i] ** 2);
    const torque = arms[row[0]].inverseDynamics(q, v, a);
    assert.equal(torque.length, 6);
    const moment = [-1.5, 0.75, 3.5], force = [14, -27, 8], offset = [0.125, -0.0625, 0.25];
    const loaded = [{ moment }, { force, offset },
        { force: force.map(x => -x), moment: moment.map(x => -x), offset }]
        .map(load => arms[row[0]].inverseDynamics(q, v, a, undefined, load));
    [q, v, a, torque, ...loaded].forEach((values, field) => values.forEach((value, j) => {
        const expected = row[2 + 6 * field + j];
        assert.ok(Math.abs(value - expected) < [2e-12, 1e-11, 1e-7, 2e-7][Math.min(3, field)],
            `sample ${index} field ${field} motor ${j}: ${value} vs ${expected}`);
    }));
}
const zero = new Float64Array(6);
const gravity = [0, -4, -9];
const arm = arms[1];
assert.deepEqual(arm.inverseDynamics(amplitudes, zero, zero, gravity), arm.sample(amplitudes, gravity).compensation);
assert.throws(() => arm.inverseDynamics(zero, zero, [0]), RangeError);
assert.throws(() => arm.inverseDynamics(zero, Array(6).fill(NaN), zero), RangeError);
assert.throws(() => arm.inverseDynamics(zero, zero, zero, [0, 0, Infinity]), RangeError);
assert.throws(() => arm.inverseDynamics(zero, Array(6).fill(Number.MAX_VALUE), zero), RangeError);
for (const bad of [null, [1, 2, 3], { torque: [0, 1, 2] }, { force: [0, NaN, 0] },
    { moment: [1] }, { offset: [1, 2, Infinity] }]) {
    assert.throws(() => arm.inverseDynamics(zero, zero, zero, gravity, bad), RangeError);
}

const point = await createIndustrialArm(source, { lengths, payload: { mass: 3, offset: [0.125, 0, 0] } });
const motor = point.inverseDynamics(zero, zero, [0, 0, 0, 0, 0, 4], [0, 0, 0])[5];
assert.ok(Math.abs(motor - 4 * (1 + 3 * 0.125 ** 2)) < 1e-12);
for (const payload of [null, {}, { mass: -1 }, { mass: Infinity }, { mass: 1, offset: [0, NaN, 0] },
    { mass: 3, inertia: [1, 1, 3] }, { mass: 3, inertia: [1, -1, 1] }, { mass: 3, center: [1, 0, 0] }]) {
    await assert.rejects(createIndustrialArm(source, { lengths, payload }), RangeError);
}
const staticPayload = point.sample(amplitudes, gravity).compensation;
const staticForce = arms[0].inverseDynamics(amplitudes, zero, zero, gravity,
    { force: gravity.map(g => 3 * g), offset: [0.125, 0, 0] });
staticPayload.forEach((tau, i) => assert.ok(Math.abs(tau - staticForce[i]) < 1e-12));
