// Replay ChFunctionSequence, including the forward derivative across joins.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSequence } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-sequence.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const a = t => [2 - t + 0.5*t*t + 0.25*t**3, -1 + t + 0.75*t*t, 1 + 1.5*t, 1.5];
const b = t => new Float64Array([-3 + 2*t - t*t, 2 - 2*t, -2, 0]);
assert.equal(rows.length, 90);
for (let id = 0; id < 6; ++id) {
    const outer = id === 5 ? { fillet: true } : { sample: a };
    const inner = id === 4 ? { fillet: true } : { sample: b };
    const seq = await createSequence(module, [
        { ...outer, duration: 1, weight: 0.5, c0: id === 2, c1: id === 2, c2: id === 2 },
        { ...inner, duration: 0.5, weight: 2, c0: id === 1 || id === 3,
            c1: id === 1 || id === 2, c2: id === 1 || id === 3 },
        { ...outer, duration: 1, weight: -1, c0: id !== 0, c1: id !== 0, c2: id !== 0 },
    ], { start: -0.5, clamped: id % 2 === 1 });
    assert.deepEqual([seq.start, seq.end], [-0.5, 2]);
    for (const row of rows.slice(15 * id, 15 * (id + 1))) {
        const x = row[1];
        assert.deepEqual([row[0], row.length, seq.weight(x)], [id, 7, row[6]]);
        const values = seq.sample(x);
        assert.equal(values.length, 4);
        values.forEach((v, j) => assert.ok(Math.abs(v - row[j + 2]) <= (j === 3 ? 5e-8 : 1e-12),
            `${id} at ${x}, d${j}: ${v} vs ${row[j + 2]}`));
    }
}
const segment = { duration: 1, sample: a };
for (const bad of [[], [null], [{ duration: 1 }], [{ ...segment, fillet: true }],
    [{ ...segment, duration: 0 }], [{ ...segment, weight: NaN }], [{ ...segment, c2: 1 }],
    [{ ...segment, sample: () => [1, 2, 3] }], [{ ...segment, sample: async () => a(0) }]]) {
    await assert.rejects(createSequence(module, bad), RangeError);
}
for (const options of [{ clamped: 1 }, { start: Infinity }, { start: Number.MAX_VALUE }, { clamp: true }]) {
    await assert.rejects(createSequence(module, [segment], options), RangeError);
}
// ChFseqNode(): duration 1, weight 1 and no continuity.
const nodes = [{ sample: a }, { sample: b }];
const plain = await createSequence(module, nodes);
const spelled = await createSequence(module, nodes.map(n => ({ ...n, duration: 1, weight: 1, c0: false, c1: false, c2: false, fillet: false })));
assert.deepEqual([plain.start, plain.end, plain.weight(1.5)], [0, 2, 1]);
assert.deepEqual(plain.sample(1.5), spelled.sample(1.5));
assert.equal(plain.sample(1.5)[0], b(0.5)[0]);
const seq = await createSequence(module, [{ duration: 1, sample: t => t === 0.25 ? [0, NaN, 0, 0] : a(t) }]);
assert.throws(() => seq.sample(0.25), RangeError);
assert.throws(() => seq.sample(NaN), RangeError);
assert.throws(() => seq.weight("0.5"), RangeError);
assert.equal(seq.sample(0.5)[0], a(0.5)[0]);
console.log("ChFunctionSequence: 90 reference samples and validation passed");
