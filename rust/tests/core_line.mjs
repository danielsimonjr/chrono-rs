import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLineBSpline, createNurbs } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2]));
const data = await readFile(new URL("core-line.csv", import.meta.url), "utf8");
const rows = data.trim().split("\n").map(line => line.split(",").map(Number));
const points = [[0, 0, 0], [1, 1, 0], [1, 2, 1], [2, 1, 3], [4, 2, -1], [5, 0, 1]];
const knots = [-2, -2, -2, -2, 1, 1, 4, 4, 4, 4];
const curves = await Promise.all([
    createLineBSpline(source, { degree: 1, points: [[-1, 0, 0], [1, 0, 0]] }),
    createLineBSpline(source, { degree: 3, points, knots }),
    createLineBSpline(source, { degree: 3, points, knots, closed: true }),
    createLineBSpline(source, { degree: 3, points }),
    createNurbs(source, { degree: 2, points: [[1, 0, 0], [1, 1, 0], [0, 1, 0]], weights: [1, Math.SQRT1_2, 1] }),
]);
assert.equal(rows.length, 61);
for (const [id, t, ...expected] of rows) {
    const curve = curves[id];
    const { parameter, converged } = curve.nearest([0.3, 0.6, 0.25]);
    const values = [...curve.evaluate(t), ...curve.tangent(t), curve.sampledLength(4), parameter, Number(converged)];
    assert.equal(values.length, expected.length);
    values.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-12, [id, t, i, x, expected[i]].join(", ")));
}
assert.deepEqual(curves[2].evaluate(0), curves[2].evaluate(1));
assert.deepEqual(curves[0].nearest([0, 0, 0], 0), { parameter: 0.5, converged: true });
for (const bad of [0, -1, 0.5, NaN, 2 ** 32 + 1]) assert.throws(() => curves[0].sampledLength(bad), RangeError);
assert.throws(() => curves[0].nearest([0, 0, 0], -1), RangeError);
assert.throws(() => curves[2].evaluate(Infinity), RangeError);
for (const bad of [{ degree: 0 }, { closed: 1 }, { weights: [] }, { knots: [1] }]) {
    await assert.rejects(createLineBSpline(source, { degree: 3, points, ...bad }), RangeError);
}
