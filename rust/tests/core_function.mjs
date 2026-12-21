// Replay ChFunction scalar callbacks, motion coefficients and live integral tables.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFunctionLambda, createFunctionAnalysis, createScalarFunctions,
    createMotionProfiles, createIntegral } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("core-function.csv")).trim().split("\n").map(s => s.split(",").map(Number));
assert.equal(rows.length, 54);
const analysis = await createFunctionAnalysis(source);
const { coefficients, outputAscii } = analysis;
const laws = await createScalarFunctions(source);
const profiles = await createMotionProfiles(source);
const cubic = x => ((x - 2) * x + 1) * x - 4;
const callbacks = [
    await createFunctionLambda(source, cubic),
    await createFunctionLambda(source, cubic, { first: x => (3 * x - 4) * x + 1 }),
    await createFunctionLambda(source, cubic, { second: x => 6 * x - 4 }),
];
const integral = await createIntegral(source, cubic, { start: -0.5, end: 1, samples: 9, offset: 0.5 });
assert.deepEqual(integral.settings(), { start: -0.5, end: 1, samples: 9, offset: 0.5, order: 1 });
const samples = [
    ...callbacks.map(f => f.sample),
    x => laws.poly23(x, 3, -0.25, 0.75),
    x => laws.poly345(x, -2, 1),
    x => profiles.constAcc(x, 2, 0.25, 0.75, 1),
    x => profiles.constAcc(x, -1.25, 0.375, 0.375, 1.25),
    integral.sample, integral.sample,
];
const factors = [coefficients(), coefficients(), coefficients(), coefficients("poly23"), coefficients("poly345"),
    coefficients("constAcc", 0.25, 0.75, 1), coefficients("constAcc", 0.375, 0.375, 1.25),
    coefficients(), coefficients()];
let text = "", peak = 0;
for (const [id, f] of samples.entries()) {
    if (id === 8) {
        const options = { start: -0.125, end: 0.625, samples: 7, offset: -1, order: 3 };
        integral.setup({ ...options, integrand: x => 3 - 0.25 * x });
        assert.deepEqual(integral.settings(), options);
    }
    const table = analysis.sampleUpTo(f, -0.375, 0.75, 0.1875, 3);
    assert.equal(table.length, 6);
    for (const [i, row] of table.entries()) {
        const x = row[0], order = i - 1, callback = callbacks[id];
        callback?.update(x);
        const value = callback ? callback.derivative(x, order) : row[order >= 1 && order <= 3 ? order + 1 : 1];
        const { max, min, mean, squaredMean, integral: total } = analysis.analyze(f, -0.375, 0.75, 0.1875, order);
        const { positiveAcceleration, negativeAcceleration, velocity } = factors[id];
        const actual = [id, x, callback?.weight(x) ?? 1, positiveAcceleration, negativeAcceleration, velocity, order,
            value, max, min, mean, squaredMean, total, table.length, ...row.slice(1)];
        const expected = rows[id * 6 + i];
        assert.equal(actual.length, expected.length);
        actual.forEach((v, j) => {
            const error = Math.abs(v - expected[j]);
            assert.ok(error < 1e-12, `case ${id} row ${i} col ${j} ${v} vs ${expected[j]}`);
            peak = Math.max(peak, error);
        });
    }
    text += outputAscii(f, -0.45, 0.933, 12, id % 2 ? "\t" : ",");
}
for (const args of [[-0, 0.00013, 9, "|"], [99999996, 100000004, 9], [9.99999999e-5, 1.00000003e-4, 3, ":"],
    [-1.25e108, 1.25e108, 5, " "]]) text += outputAscii(x => x, ...args);
assert.equal(text, await read("core-function.txt"));

// A rejected setup must keep all settings, the callable and the current samples.
const previous = integral.settings(), old = integral.sample(0.125);
for (const options of [null, { end: -1 }, { samples: 1 }, { order: 2 ** 31 }, { integrand: NaN },
    { other: 2 }, { integrand: () => Number.MAX_VALUE }, { integrand: () => integral.setup() }]) {
    assert.throws(() => integral.setup(options), RangeError);
    assert.deepEqual(integral.settings(), previous);
    assert.deepEqual(integral.sample(0.125), old);
}
integral.setup();
assert.deepEqual(integral.sample(0.125), old);
let value = 0;
const custom = await createFunctionLambda(source, () => value, {
    weight: x => value + x, update: x => { value = x; }, third: () => 7,
});
custom.update(3);
assert.equal(custom.weight(1), 4);
assert.equal(custom.derivative(0), 0);
assert.deepEqual(custom.sample(0), [3, 0, 0, 7]);
assert.equal(custom.derivative(0, 2147483647), 3);
assert.throws(() => custom.derivative(0, 2147483648), RangeError);
await assert.rejects(createFunctionLambda(source, cubic, { first: 1 }), RangeError);
const bad = await createFunctionLambda(source, cubic, { second: () => NaN });
assert.throws(() => bad.derivative(0, 3), RangeError);
for (const args of [["unrecognized"], ["constAcc", 0.25, 1, 1], ["constAcc", 0.5, 0.25, 1],
    ["constAcc", 0.5, 0.75, Infinity], ["poly23", 2]]) assert.throws(() => coefficients(...args), RangeError);
for (const args of [[1, 1, 3], [0, 1, 1], [0, 1, 1_000_001], [0, 1, 2, "\n"], [1e20, 1e20 + 16384, 10]]) {
    assert.throws(() => outputAscii(() => assert.fail(), ...args), RangeError);
}
assert.throws(() => outputAscii(() => NaN, 0, 1, 3), RangeError);
assert.throws(() => outputAscii(() => ["1", 2, 3, 4], 0, 1, 3), RangeError);
assert.equal(outputAscii(x => {
    assert.equal(outputAscii(t => t, 0, 1, 2), "0,0\n1,1\n");
    return x * x;
}, 0, 2, 3), "0,0\n1,1\n2,4\n");
console.log(`ChFunction maximum error ${peak}, 134 ASCII records identical`);
