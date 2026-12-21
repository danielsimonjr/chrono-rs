// Reproduce with src/tests/rust/slider-assembly.sh BUILD OUT --explicit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = await table("explicit-slider.csv");
const biases = await table("explicit-slider-bias.csv");
const methods = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA", "HEUN", "LEAPFROG"];
const setup = joint => createSliderAssembly(source,
    { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
for (const penalty of [null, { stiffness: 1000, damping: 3.5 }]) {
    for (const [idx, method] of methods.entries()) {
        for (const joint of ["lock", "mate"]) {
            const kind = +(joint === "mate");
            const model = await setup(joint);
            assert.equal(model.removedConstraints, 1);
            for (let frame = 1; frame <= 12; frame++) {
                const stiffness = frame >= 5 && frame <= 8 ? 400 : 10;
                const report = model.stepExplicit(1 / 128, method, { stiffness, penalty });
                const state = model.state();
                assert.equal(report.solveCalls, model.counts().step.solveCalls);
                const r = rows.shift();
                assert.equal(r.length, 37);
                assert.deepEqual(r.slice(0, 9), [kind, idx, penalty?.stiffness ?? 0, penalty?.damping ?? 0,
                    frame, stiffness, state.time, report.solveCalls, report.lumpingError]);
                const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
                const fields = [...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration),
                    ...state.multipliers];
                fields.forEach((x, i) => {
                    const y = r[9 + i];
                    assert.ok(Math.abs(x - y) < (i < 12 ? 2e-12 : 2e-10),
                        `${method} ${joint} frame ${frame} field ${i}: ${x} vs ${y}`);
                });
            }
            const bias = biases.shift();
            assert.equal(bias.length, 23);
            assert.deepEqual(bias.slice(0, 3), [kind, idx, +!!penalty]);
            const before = model.state();
            for (const forward of [false, true]) {
                const result = model.constraintBias(1 / 12800, forward);
                assert.equal(result.length, 10);
                result.forEach((value, i) => assert.ok(Math.abs(value - bias[3 + i + 10 * forward]) < 2e-10));
            }
            assert.deepEqual(model.state(), before);
        }
    }
}
assert.equal(rows.length, 0);
assert.equal(biases.length, 0);

const a = await setup("lock"), b = await setup("lock");
for (let i = 0; i < 4; ++i) {
    a.stepExplicit(1 / 128, "HEUN", { penalty: {} });
    b.stepExplicit(1 / 128, "HEUN", { penalty: { damping: 3.5 } });
}
assert.throws(() => a.stepExplicit(1e100, "HEUN", { stiffness: Number.MAX_VALUE, penalty: {} }), RangeError);
for (const options of [{ penalty: { damping: -1 } }, { penalty: { stiffness: Infinity } },
    { penalty: { error: 0 } }, { stiffness: -1 }, { beta: 0.1 }])
    assert.throws(() => a.stepExplicit(1 / 128, "HEUN", options), RangeError);
assert.throws(() => a.constraintBias(0, 1), RangeError);
assert.throws(() => a.constraintBias(NaN), RangeError);
assert.throws(() => a.stepExplicit(1 / 128, "NEWMARK"), RangeError);
assert.deepEqual(a.state(), b.state());
assert.deepEqual(a.counts(), b.counts());
a.stepExplicit(1 / 128, "HEUN", { penalty: {} });
b.stepExplicit(1 / 128, "HEUN", { penalty: {} });
assert.deepEqual(a.state(), b.state());

const reduced = await createSliderPendulum(source);
assert.equal(reduced.stepExplicit(1 / 128).solveCalls, 1);
assert.equal(reduced.constraintBias().length, 2);
assert.ok(Math.abs(reduced.state().acceleration[2] + 2) < 1e-13);
console.log("Explicit slider steps matched 288 C++ endpoints and 48 bias vectors");
