import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMatrixBatch } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const batch = await createMatrixBatch(module);
const text = await readFile(new URL("multicore-matrix.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 13);
assert.ok(rows.every(row => row.length === 187));
const pack = (start, width) => new Float64Array(rows.flatMap(row => row.slice(start, start + width)));
const a = pack(0, 9), b = pack(9, 9), u = pack(18, 3), v = pack(21, 3), s = pack(24, 1);
const cases = [
    ["multiply", 9, a, b], ["transposeMultiply", 9, a, b], ["multiplyTranspose", 9, a, b],
    ["multiplyVector", 3, a, u], ["transpose", 9, a], ["normalEquations", 6, a],
    ["outerProduct", 9, u, v], ["skewSymmetric", 9, u], ["add", 9, a, b],
    ["subtract", 9, a, b], ["scale", 9, a, s], ["abs", 9, a], ["determinant", 1, a],
    ["trace", 1, a], ["adjoint", 9, a], ["adjointTranspose", 9, a],
    ["inverse", 9, a], ["inverseTranspose", 9, a], ["norm", 1, a], ["normSquared", 1, a],
    ["innerProduct", 1, a, b], ["doubleDot", 1, a, b], ["largestColumnNormalized", 3, a],
    ["skewSymmetricAlt", 9, u], ["diagonalMultiply", 9, u, a],
];
let column = 25;
for (const [name, width, x, y] of cases) {
    const result = batch[name](x, y);
    const expected = pack(column, width);
    assert.ok(result instanceof Float64Array);
    assert.equal(result.length, expected.length);
    for (const [i, value] of result.entries()) {
        assert.ok(Math.abs(value - expected[i]) <= 1e-13 * Math.max(1, Math.abs(expected[i])), name + " at " + i);
    }
    assert.equal(batch[name]([], []).length, 0);
    assert.throws(() => batch[name](x.subarray(1), y), RangeError);
    column += width;
}
assert.equal(column, 187);
const product = batch.multiply(a, b);
assert.deepEqual(batch.transposeMultiply(a, b), batch.multiply(batch.transpose(a), b));
assert.deepEqual(batch.multiplyTranspose(a, b), batch.multiply(a, batch.transpose(b)));
assert.deepEqual(batch.multiply(a, b), product);
assert.deepEqual(Array.from(batch.multiplyVector([1, 2, 4, 5, 6, 7, 8, 9, 10], [1, 2, 3])), [35, 41, 48]);
assert.throws(() => batch.multiply(a, b.subarray(9)));
assert.throws(() => batch.scale(a, [NaN]));
assert.throws(() => batch.largestColumnNormalized(new Float64Array(9)));
assert.throws(() => batch.skewSymmetric(new Float64Array(3 * 65537)));
assert.throws(() => batch.scale(new Float64Array(9).fill(Number.MAX_VALUE), [2]));
assert.equal(batch.trace(new Float64Array(9 * 65536)).length, 65536);
const { exports: raw } = await WebAssembly.instantiate(module);
raw.mesh_values(9);
assert.equal(raw.multicore_matrix(25, 9), -1);
assert.equal(raw.multicore_matrix(0, 10), -1);
assert.equal(raw.multicore_matrix(0, 9), -1);
