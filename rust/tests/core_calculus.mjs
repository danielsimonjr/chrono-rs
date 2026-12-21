import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDerivative, createFunctionLambda, createIntegral } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-calculus.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 99);
const p = await createFunctionLambda(source, t => 2 - 0.75*t + 0.25*t*t, { first: t => -0.75 + 0.5*t });
const q = await createFunctionLambda(source, t => 0.5*t - t*t, { first: t => 0.5 - 2*t });
async function linked() {
    const d = await createDerivative(source, p);
    const i = await createIntegral(source, d, { start: -0.5, end: 1, samples: 9, offset: 0.25 });
    return createDerivative(source, i);
}
const original = await linked();
// Keep a separate table for comparison with the original C++ clone.
const independent = await linked();
let peak = 0;
for (let phase = 0; phase < 9; ++phase) {
    const outer = phase === 8 ? independent : original;
    const i = outer.operand;
    switch (phase) {
        case 1:
            i.integrand.setOrder(-3);
            outer.setOrder(8);
            i.setOrder(0);
            i.setOffset(-2);
            i.integrand.setOperand(q);
            break;
        case 2: i.setInterval(-1, 0.75); break;
        case 3: case 7: i.setup(); break;
        case 4: i.setSamples(9); break;
        case 5:
            i.setSamples(5);
            i.setup();
            break;
        case 6:
            i.setIntegrand(await createDerivative(source, p));
            i.setStart(-0.75);
            i.setEnd(0.625);
            break;
    }
    const d = i.integrand;
    assert.equal(d.operand, phase >= 1 && phase < 6 ? q : p);
    const { start, end, samples, offset, order } = i.settings();
    for (const row of rows.slice(11*phase, 11*(phase + 1))) {
        assert.equal(row.length, 21);
        assert.deepEqual(row.slice(0, 8), [phase, start, end, samples, offset, order, d.order, outer.order]);
        const x = row[8];
        const actual = [...d.sample(x), ...i.sample(x), ...outer.sample(x)];
        assert.equal(actual.length, 12);
        actual.forEach((v, j) => {
            const error = Math.abs(v - row[9+j]);
            peak = Math.max(peak, error);
            assert.ok(error < 1e-12, `phase ${phase} x=${x} field ${j}: ${v} vs ${row[9+j]}`);
        });
    }
}

const i = original.operand;
const before = i.settings();
const values = i.sample(0.125);
const fn = i.integrand;
for (const v of [NaN, Infinity, -Infinity, "1"]) {
    for (const setter of [i.setStart, i.setEnd, i.setSamples, i.setOffset, i.setOrder, original.setOrder]) {
        assert.throws(() => setter(v), RangeError);
    }
}
for (const n of [0, 1, 2.5, 1_000_001, 2**32 + 5]) assert.throws(() => i.setSamples(n), RangeError);
for (const n of [2**31, -(2**31) - 1, 1.5]) {
    assert.throws(() => original.setOrder(n), RangeError);
    assert.throws(() => i.setOrder(n), RangeError);
}
assert.throws(() => i.setInterval(1, 1), RangeError);
assert.throws(() => i.setStart(2), RangeError);
assert.throws(() => i.setEnd(-2), RangeError);
assert.throws(() => i.setIntegrand(null), RangeError);
assert.throws(() => i.setup({ integrand: () => i.setOffset(0) }), RangeError);
assert.throws(() => original.setOperand(original), RangeError);
assert.throws(() => original.setOperand({ value: 1 }), RangeError);
assert.deepEqual(i.settings(), before);
assert.deepEqual(i.sample(0.125), values);
assert.equal(i.integrand, fn);
assert.equal(original.operand, i);
assert.equal(original.order, 8);
for (const options of [null, { order: NaN }, { order: 2**31 }, { unexpected: true }]) {
    await assert.rejects(createDerivative(source, p, options), RangeError);
}
const numeric = await createDerivative(source, x => 3*x, { order: 0 });
assert.ok(Math.abs(numeric(0.25) - 3) < 1e-9);
const nested = await createDerivative(source, numeric);
numeric.setOperand(nested);
assert.throws(() => numeric(0), RangeError);
numeric.setOperand(p);
assert.equal(numeric(0.25), p.derivative(0.25));
assert.throws(() => numeric(NaN), RangeError);
console.log(`Linked derivatives and integrals passed (99 C++ records, peak error ${peak})`);
