import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFunctionLambda, createScalarFunctions } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2]));
const csv = await readFile(new URL("core-lambda.csv", import.meta.url), "utf8");
const data = csv.trim().split("\n").map(line => line.split(",").map(Number));
const fs = await Promise.all([x => x * (x*x - 3) + 0.5, Math.abs, x => (x - 1e10) * 0.25]
    .map(f => createFunctionLambda(source, f)));
assert.equal(data.length, 24);
for (const [id, x, ...expected] of data) {
    assert.equal(fs[id](x), expected[0]);
    assert.deepEqual(fs[id].sample(x), expected);
}
await assert.rejects(createFunctionLambda(source, 0), RangeError);
const bad = await createFunctionLambda(source, () => NaN);
assert.throws(() => bad.sample(0), RangeError);
assert.throws(() => fs[0](Infinity), RangeError);

// Switching between two interpolators or an invalid setup must preserve both.
const scalar = await createScalarFunctions(source);
const points = [[1, 2], [0, 0]];
const a = scalar.interpolator(points);
const b = scalar.interpolator([[0, 3], [1, 4]], true);
points[1][1] = 99;
assert.equal(a(0.25)[0], 0.5);
assert.equal(b(2)[0], 5);
assert.throws(() => scalar.interpolator([[1, 2], [1, 3]]), RangeError);
assert.equal(b(2)[0], 5);
assert.equal(a(0.25)[0], 0.5);
