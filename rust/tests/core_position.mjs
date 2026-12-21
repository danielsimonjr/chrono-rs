// ChFunctionPosition, ChFunctionPositionXYZFunctions and ChFunctionPositionLine.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
    createLineBSpline, createLinePath, createNurbs,
    createPositionFunction, createPositionLine, createPositionXYZ,
} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-position.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const points = [[1, 0, 0.5], [2, -1, 0], [-1, 1, 1], [0, 0.5, -1]];
const segment = await createLinePath(module, { pieces: [
    { type: "segment", start: [1, -2, 0.5], end: [-3, 1, 1] },
] });
const line = await createLineBSpline(module, { degree: 3, points });
const scaled = await createLineBSpline(module, {
    degree: 3, points, knots: [-2, -2, -2, -2, 4, 4, 4, 4],
});
const circle = await createNurbs(module, {
    degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0]], weights: [1, Math.SQRT1_2, 1],
});

const space = t => [0.125 + 0.75 * t - 0.25 * t * t, 0.75 - 0.5 * t, -0.5, 0];
const laws = [
    await createPositionXYZ(module, {
        x: t => [-0.125 + 0.875 * t, 0.875, 0],
        y(t) {
            const w = Math.PI, phase = w * t + 0.125, y = 0.625 * Math.sin(phase);
            return new Float64Array([y - 0.25, 0.625 * w * Math.cos(phase), -w * w * y]);
        },
        z: space,
    }),
    await createPositionLine(module, { line: segment, space }),
    await createPositionLine(module, { line }),
    await createPositionLine(module, { line, space }),
    await createPositionLine(module, { line: scaled, space: t => [1 - t, -1, 0] }),
    await createPositionLine(module, { line: circle, space: t => [0.125 + 0.75 * t, 0.75, 0] }),
    await createPositionFunction(module, t => [t * t * t, 0.5 - t * t, t + 0.25]),
];

assert.equal(rows.length, laws.length * 15);
for (const [i, row] of rows.entries()) {
    const [id, t] = row;
    assert.deepEqual([id, t, row.length], [Math.floor(i / 15), (i % 15 + 1) / 16, 11]);
    const result = laws[id].evaluate(t);
    assert.deepEqual(result.position, laws[id].position(t));
    const actual = [...result.position, ...result.velocity, ...result.acceleration];
    assert.equal(actual.length, 9);
    for (const [k, value] of actual.entries()) {
        const tolerance = k >= 6 && id !== 0 ? 2e-7 : k >= 3 && id === 1 ? 1e-7 : 1e-12;
        assert.ok(Math.abs(value - row[k + 2]) <= tolerance,
            "case " + id + " at " + t + " component " + k + " = " + value + " vs " + row[k + 2]);
    }
}
const regular = laws[2].evaluate(0.5), retimed = laws[3].evaluate(0.5);
assert.notDeepEqual(retimed.position, regular.position);
assert.notDeepEqual(retimed.velocity, regular.velocity);
assert.deepEqual(retimed.acceleration, regular.acceleration);
const arc = await createPositionLine(module, { line: circle });
assert.deepEqual(arc.position(0), [1, 0, 0]);
assert.throws(() => arc.evaluate(0), RangeError); // Central difference leaves the curve domain.
for (const factory of [createPositionLine, createPositionXYZ]) {
    const rest = await factory(module);
    assert.deepEqual(rest.evaluate(1), { position: [0, 0, 0], velocity: [0, 0, 0], acceleration: [0, 0, 0] });
    for (const bad of [null, [], { typo: 1 }]) await assert.rejects(factory(module, bad), RangeError);
}
for (const law of laws) {
    assert.throws(() => law.position(Infinity), RangeError);
    assert.throws(() => law.evaluate(NaN), RangeError);
}
await assert.rejects(createPositionFunction(module, null), RangeError);
await assert.rejects(createPositionXYZ(module, { y: 0 }), RangeError);
await assert.rejects(createPositionLine(module, { line: { evaluate() {} } }), RangeError);
await assert.rejects(createPositionLine(module, { space: false }), RangeError);
for (const bad of [0, [0, 1], [0, 1, 2, 3, 4], [0, Infinity, 0], [NaN, 0, 0], [0, 0, "1"]]) {
    const xyz = await createPositionXYZ(module, { x: () => bad });
    const motion = await createPositionLine(module, { line, space: () => bad });
    assert.throws(() => xyz.evaluate(0), RangeError);
    assert.throws(() => motion.evaluate(0), RangeError);
}
const buf = new Float64Array(3);
const callback = await createPositionFunction(module, t => buf.fill(t * t));
assert.deepEqual(callback.position(0), [0, 0, 0]);
assert.ok(callback.evaluate(0).acceleration.every(a => Math.abs(a - 2) < 1e-14));
const invalid = await createPositionFunction(module, t => [0, 0, t > 0 ? Number.MAX_VALUE : 0]);
assert.throws(() => invalid.evaluate(0), RangeError);
assert.deepEqual(invalid.position(0), [0, 0, 0]);

const { exports: wasm } = await WebAssembly.instantiate(module);
for (const [mode, n] of [[0, 8], [1, 10], [2, 15], [3, 9]]) {
    wasm.mesh_values(n);
    assert.equal(wasm.position_law_sample(mode), 0);
}
