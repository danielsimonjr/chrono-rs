import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMatrixBatch } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const batch = await createMatrixBatch(module);
const text = await readFile(new URL("multicore-svd.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 13);
assert.ok(rows.every(row => row.length === 48));
const a = new Float64Array(rows.flatMap(row => row.slice(0, 9)));
const factors = batch.svd(a);
const polar = batch.polar(a);
assert.equal(factors.length, 21 * rows.length);
assert.equal(polar.length, 18 * rows.length);
const close = (actual, expected, tolerance = 1e-12) => {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) <= tolerance, `${x} vs ${expected[i]}`));
};
for (const [i, row] of rows.entries()) {
    const triple = factors.subarray(21 * i, 21 * (i + 1));
    const pair = polar.subarray(18 * i, 18 * (i + 1));
    const u = triple.subarray(0, 9), sigma = triple.subarray(9, 12), v = triple.subarray(12);
    const r = pair.subarray(0, 9), s = pair.subarray(9);
    assert.ok(sigma[0] >= sigma[1] && sigma[1] >= Math.abs(sigma[2]));
    if (i < 7) {
        // First row contains the original test's expected float factors.
        close(triple, row.slice(9, 30), i === 0 ? 1e-7 : 1e-12);
        close(pair, row.slice(30), i === 0 ? 5e-7 : 1e-12);
    } else {
        close(sigma, row.slice(18, 21));
    }
    for (const q of [u, v, r]) {
        close(batch.determinant(q), [1]);
        close(batch.transposeMultiply(q, q), [1, 0, 0, 0, 1, 0, 0, 0, 1]);
    }
    const ud = u.map((x, j) => x * sigma[Math.floor(j / 3)]);
    close(batch.multiplyTranspose(ud, v), row.slice(0, 9));
    close(batch.multiplyTranspose(u, v), r);
    close(batch.multiply(r, s), row.slice(0, 9));
    close(batch.transpose(s), s, 0);
}
for (const compute of [batch.svd, batch.polar]) {
    assert.equal(compute([]).length, 0);
    assert.throws(() => compute(a.subarray(1)));
    assert.throws(() => compute(a, [1]));
    assert.throws(() => compute(Array(9).fill(NaN)));
    assert.throws(() => compute(Array(9).fill(Number.MAX_VALUE)));
}
assert.deepEqual(batch.svd(a), factors);
