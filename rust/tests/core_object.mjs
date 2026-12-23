// Replay core-object.csv through Wasm. A fresh instance has its own
// identifier counter, so identifiers are consecutive as in the C++ program.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createObjectRegistry, UPDATE_FLAGS } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-object.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const r = await createObjectRegistry(module);
const code = i => {
    const n = r.name(i);
    return n === `_obj_${r.identifier(i)}` ? 1 : n === "arm" ? 2 : n === "" ? 3 : 0;
};
const a = r.create(), b = r.create();
assert.equal(r.identifier(a), 1);
const emit = (step, record, i) => [step, record, r.identifier(i) - r.identifier(a), code(i), r.tag(i), r.time(i)];
const actual = [emit(0, 0, a), emit(1, 1, b)];
r.setTag(a, 7);
r.setName(a, "arm");
assert.equal(r.update(a, 2.5, UPDATE_FLAGS.DYNAMICS), false);
actual.push(emit(2, 0, a));
const c = r.duplicate(a);
actual.push(emit(3, 2, c), emit(3, 0, a));
assert.equal(r.update(a, 3, UPDATE_FLAGS.NONE), false);
actual.push(emit(4, 0, a));
r.setName(b, "");
r.setTag(b, -5);
assert.equal(r.update(b, -1.25, UPDATE_FLAGS.NONE), false);
actual.push(emit(5, 1, b));
assert.equal(r.update(b, 0.5, UPDATE_FLAGS.UPDATE_ALL), true);
actual.push(emit(5, 1, b));
assert.deepEqual(actual, rows);

// Rejections keep the record.
const before = [r.identifier(a), r.tag(a), r.name(a), r.time(a)];
assert.throws(() => r.update(a, NaN, 0), RangeError);
assert.throws(() => r.update(a, 1, 256), RangeError);
assert.throws(() => r.setName(a, "x".repeat(4097)), RangeError);
assert.throws(() => r.setTag(a, 2 ** 31), RangeError);
assert.throws(() => r.tag(99), RangeError);
assert.throws(() => r.duplicate(-1), RangeError);
assert.deepEqual([r.identifier(a), r.tag(a), r.name(a), r.time(a)], before);
r.setName(a, "é".repeat(2048));
assert.equal(r.name(a), "é".repeat(2048));

// The registry stops at 4096 records.
const { exports: wasm } = await WebAssembly.instantiate(module);
for (let i = 0; i < 4096; i++) assert.equal(wasm.object_create(), i);
assert.equal(wasm.object_create(), -1);
assert.equal(wasm.object_duplicate(0), -1);
assert.equal(wasm.object_identifier(4095), 4096);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`core-object: ${rows.length} rows, Wasm matches`);
