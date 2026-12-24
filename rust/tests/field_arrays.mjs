// Replays field-arrays.csv (Ch3DArrayOfItems and Ch2DArrayOfItems of
// src/chrono/fea/multiphysics) through WebAssembly with createFieldArray,
// as field_arrays.rs does natively. Tolerance, declared before the
// comparison: exact (0).
const TOLERANCE = 0;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldArray } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const arrays = await createFieldArray(await readFile(path));
const rows = (await readFile(new URL("field-arrays.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number).slice(1));

const a = arrays.evaluate([2, 3, 4], (i, j, l) => 100 * i + 10 * j + l, [3, 2, 2], [[1, 1, 1], [2, 1, 0], [0, 0, 4]]);
assert.deepEqual(a.list, rows[0]);
assert.deepEqual(a.resized, rows[1]);
assert.deepEqual(a.at.slice(0, 2), rows[2]);
assert.equal(a.at[2], null, "index beyond its dimension");
const b = arrays.evaluate([3, 4], (i, j) => 10 * i + j, [2, 5], [[1, 2], [1, 4], [2, 0]]);
assert.deepEqual(b.list, rows[3]);
assert.deepEqual(b.resized, rows[4]);
assert.deepEqual(b.at.slice(0, 2), rows[5]);
assert.equal(b.at[2], null);
const empty = [arrays.evaluate([0, 0, 0], () => 0, [0, 0, 0]), arrays.evaluate([0, 0], () => 0, [0, 0])];
assert.deepEqual(empty.map(e => e.list.length), rows[6]);
// Rejections and limits: the largest array (2^20 items) and one above it.
assert.throws(() => arrays.evaluate([2, 2], () => 0, [2]));
assert.equal(arrays.evaluate([1 << 10, 1 << 10], () => 1, [1, 1]).list.length, 1 << 20);
assert.throws(() => arrays.evaluate([(1 << 20) + 1, 1], () => 1, [1, 1]));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_arrays: ${rows.length} rows, exact`);
