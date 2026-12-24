import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFunctionAnalysis } from "../web/chrono.mjs";

const { analyze, sampleUpTo } = await createFunctionAnalysis(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const cubic = x => [((x - 2) * x + 1) * x - 4, (3 * x - 4) * x + 1, 6 * x - 4, 6];
const csv = await readFile(new URL("core-analysis.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n");
assert.equal(lines.length, 36);
for (const line of lines) {
    const [a, b, h, d, max, min, mean, squaredMean, integral, n, ...table] = line.split(",").map(Number);
    const actual = analyze(cubic, a, b, h, d);
    assert.deepEqual([actual.max, actual.min, actual.mean, actual.squaredMean, actual.integral],
        [max, min, mean, squaredMean, integral]);
    const rows = sampleUpTo(cubic, a, b, h, 3);
    assert.equal(rows.length, n);
    assert.deepEqual(rows.flat(), table);
}

const nested = x => {
    assert.equal(analyze(cubic, 0, 0.3, 0.1).count, 3);
    return cubic(x);
};
assert.equal(analyze(nested, 0, 1, 0.25).count, 5);
assert.deepEqual(sampleUpTo(nested, 0, 1, 0.5), [[0, -4], [0.5, -3.875]]);
for (const args of [[2, 1, 1], [0, 1, 0], [0, 1, -1], [1e20, 2e20, 1], [0, Infinity, 1]]) {
    assert.throws(() => analyze(cubic, ...args), RangeError);
    assert.throws(() => sampleUpTo(cubic, ...args), RangeError);
}
assert.throws(() => analyze(() => [NaN, 0, 0, 0], 0, 1, 1), RangeError);
assert.throws(() => analyze(() => [1], 0, 1, 1), RangeError);
assert.throws(() => sampleUpTo(cubic, 0, 1, 1, 4), RangeError);
assert.throws(() => sampleUpTo(cubic, 0, 1000001, 1), RangeError);
