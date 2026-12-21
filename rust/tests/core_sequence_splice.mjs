// Live ChFunctionSequence insertions and removals. Callbacks can be shared.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSequence } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-sequence-splice.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 160);
const a = t => [2 - t + 0.5*t*t, -1 + t, 1, 0];
const b = t => [-3 + 2*t - t*t, 2 - 2*t, -2, 0];
const tail = { sample: b, duration: 0.5, weight: -1, c0: true, c1: true, c2: true };
const seq = await createSequence(module, [{ sample: a, duration: 1, weight: 0.5 }],
    { start: -2.5, clamped: true });
const edits = [
    () => {},
    () => seq.insert(seq.length, tail),
    () => seq.insert(1, { fillet: true, duration: 0.75, weight: 2 }),
    () => seq.insert(1, { fillet: true, duration: 1, weight: 3 }),
    () => seq.insert(0, { sample: b, duration: 0.25, weight: 4, c1: true }),
    () => { seq.setStart(-1.25); seq.remove(0); },
    () => seq.remove(seq.length - 1),
    () => seq.insert(seq.length, tail),
    () => seq.remove(1),
    () => seq.remove(seq.length - 1),
    () => seq.setup(),
    () => seq.remove(0),
    () => seq.setup(),
    () => seq.insert(0, tail),
    () => seq.insert(seq.length, tail),
];
let cursor = 0;
for (const [phase, edit] of edits.entries()) {
    edit();
    for (let i = 0; i < seq.length; ++i) {
        const n = seq.node(i);
        for (let j = 0; j < 4; ++j) {
            const row = rows[cursor++];
            assert.equal(row.length, 22);
            assert.deepEqual(row.slice(0, 16), [phase, seq.length, i, seq.start, +seq.clamped,
                n.start, n.end, n.duration, n.weight, +n.c0, +n.c1, +n.c2, +n.fillet, ...n.offsets]);
            const x = row[16];
            assert.equal(seq.weight(x), row[21]);
            const sample = seq.sample(x);
            assert.equal(sample.length, 4);
            sample.forEach((v, k) => assert.ok(Math.abs(v - row[17+k]) < (k === 3 ? 1e-7 : 1e-12),
                `phase ${phase} x=${x} d${k}: ${v} vs ${row[17+k]}`));
        }
    }
    assert.equal(seq.end, seq.node(seq.length - 1).end);
}
assert.equal(cursor, rows.length);
assert.equal(seq.node(0).sample, b);
assert.equal(seq.node(2).sample, b);

let valid = true;
const guarded = { duration: 1, sample: t => valid ? a(t) : [NaN, 0, 0, 0] };
const check = await createSequence(module, [guarded, tail, guarded]);
const before = [check.node(0), check.node(1), check.node(2)];
for (const index of [-1, 4, NaN, 0.5, "1"]) {
    assert.throws(() => check.remove(index), RangeError);
    assert.throws(() => check.insert(index, tail), RangeError);
}
assert.throws(() => check.remove(check.length), RangeError);
for (const bad of [null, { duration: 1 }, { ...tail, duration: 0 },
    { ...tail, sample: () => [NaN, 0, 0, 0] }, { ...tail, sample: () => check.remove(0) }]) {
    assert.throws(() => check.insert(1, bad), RangeError);
}
valid = false;
assert.throws(() => check.remove(1), RangeError);
assert.throws(() => check.insert(1, tail), RangeError);
assert.deepEqual([check.node(0), check.node(1), check.node(2)], before);
// Head and tail removal must not evaluate surviving callbacks.
check.remove(0);
check.remove(1);
assert.equal(check.length, 1);
assert.deepEqual(check.node(0), before[1]);
assert.throws(() => check.remove(0), RangeError);

// Raw splices reject malformed post-edit tables and out-of-range indices.
const { exports: wasm } = await WebAssembly.instantiate(module);
function upload(values) {
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
}
const record = [1, 1, 0, ...a(0), ...a(1)];
upload(record);
assert.equal(wasm.sequence_new(0, 0), 1);
for (const values of [[...record, 0], record, [...record, ...record, ...record],
    [...record, 2, ...record.slice(1)]]) {
    upload(values);
    assert.ok(Number.isNaN(wasm.sequence_insert(0)));
}
upload([...record, ...record]);
assert.ok(Number.isNaN(wasm.sequence_insert(2)));
assert.equal(wasm.sequence_insert(0), 2);
upload([2, ...record.slice(1)]);
assert.ok(Number.isNaN(wasm.sequence_remove(0)));
upload(record);
assert.ok(Number.isNaN(wasm.sequence_remove(2)));
assert.equal(wasm.sequence_remove(1), 1);
console.log("Live sequence splicing passed (160 reference records)");
