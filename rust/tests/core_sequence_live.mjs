// ChFunctionSequence edits and shared callback changes across Setup.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSequence } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-sequence-live.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 144);

let edited = false;
const a = t => edited ? [5 + 0.25*t - 0.5*t*t, 0.25 - t, -1, 0] : [2 - t + 0.5*t*t, -1 + t, 1, 0];
const b = t => [-3 + 2*t - t*t, 2 - 2*t, -2, 0];
const seq = await createSequence(module, [
    { duration: 1, weight: 0.5, sample: a },
    { duration: 0.75, weight: 2, fillet: true },
    { duration: 0.5, weight: -1, c1: true, c2: true, sample: b },
    { duration: 1, weight: 3, c0: true, c1: true, c2: true, sample: a },
], { start: -4, clamped: true });
assert.equal(seq.node(0).sample, seq.node(3).sample);
for (let phase = 0; phase < 9; ++phase) {
    switch (phase) {
        case 1:
            edited = true;
            seq.setStart(-2.5);
            break;
        case 2: seq.setup(); break;
        case 3: seq.setNode(2, { duration: 1.25, weight: -2, c0: true, c1: false }); break;
        case 4: seq.setNode(0, { fillet: true }); break;
        case 5: seq.setNode(3, { end: seq.node(3).start + 0.75 }); break;
        case 6: seq.setNode(2, { duration: -0.5 }); break;
        case 7: seq.setNode(3, { end: -10 }); break;
        case 8: seq.setClamped(false); break;
    }
    assert.equal(seq.length, 4);
    assert.equal(seq.node(3).end, seq.end);
    for (let j = 0; j < 16; ++j) {
        const i = Math.floor(j / 4);
        const n = seq.node(i);
        const row = rows[phase*16 + j];
        assert.equal(row.length, 21);
        assert.deepEqual(row.slice(0, 15), [
            phase, i, seq.start, +seq.clamped, n.start, n.end, n.duration, n.weight,
            +n.c0, +n.c1, +n.c2, +n.fillet, ...n.offsets,
        ]);
        assert.equal(n.sample, n.fillet ? undefined : i === 2 ? b : a);
        const x = row[15];
        assert.equal(seq.weight(x), row[20]);
        const actual = seq.sample(x);
        assert.equal(actual.length, 4);
        actual.forEach((v, k) => assert.ok(Math.abs(v - row[16+k]) < (k === 3 ? 1e-7 : 1e-12),
            `phase ${phase} x=${x} d${k}: ${v} vs ${row[16+k]}`));
    }
}

// Failed callbacks, invalid edits, and reentrant mutation preserve the active fit.
const single = await createSequence(module, [{ duration: 1, sample: a }]);
single.setStart(-2);
const saved = single.node(0);
for (const i of [-1, 1, 0.1, NaN, "0"]) {
    assert.throws(() => single.node(i), RangeError);
    assert.throws(() => single.setNode(i, { duration: 2 }), RangeError);
}
for (const patch of [null, [], { end: -1, duration: 1 }, { duration: NaN }, { end: Infinity },
    { weight: NaN }, { c2: 1 }, { start: 1 }, { fillet: true, sample: b }, { fillet: true, duration: 0 },
    { duration: Number.MIN_VALUE }, { sample: t => [0, t ? NaN : 1, 0, 0] },
    { sample: t => { single.setClamped(true); return a(t); } }]) {
    assert.throws(() => single.setNode(0, patch), RangeError);
}
assert.throws(() => single.setClamped(1), RangeError);
assert.throws(() => single.setStart(NaN), RangeError);
assert.deepEqual([single.start, single.end, single.clamped, single.node(0)], [-2, 1, false, saved]);
assert.deepEqual(single.sample(0.5), a(0.5));
single.setup();
assert.deepEqual([single.node(0).start, single.end], [-2, -1]);
single.setClamped(true);
single.setNode(0, { sample: b });
assert.deepEqual(single.sample(2), [b(1)[0], 0, 0, 0]);
console.log("Live sequence edits passed (144 reference records)");
