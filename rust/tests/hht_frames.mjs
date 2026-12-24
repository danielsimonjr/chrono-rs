// Original ChSystemNSC trace from slider-assembly.sh BUILD OUT --hht-frames.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("hht-frames.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const setup = (joint, jacobianUpdate) => createSliderAssembly(source,
    { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true, jacobianUpdate });
const factors = [1, 2, 3.25, 0.5, 2.5, 3.25, 1, 1.25, 3, 0, -1, 1e-12, 4.25];
const modes = ["EVERY_STEP", "EVERY_ITERATION", "AUTOMATIC", "EVERY_STEP"];
const totals = [0, 0, 0, 0, 0];
for (const [id, mode] of modes.entries()) {
    const policy = id === 1 ? { maxSuccessIterations: 5, requiredSuccessfulSteps: 2,
        increaseFactor: 1.5, decreaseFactor: 0.375 } : { enabled: id !== 3 };
    for (const joint of ["lock", "mate"]) {
        const model = await setup(joint, mode);
        let control = { stateTolerance: 1e-8, multiplierTolerance: 1e-8, relativeTolerance: 1e-5,
            maxIterations: id === 3 ? 2 : 6, policy };
        for (const [i, factor] of factors.entries()) {
            const dt = i >= 5 ? 1 / 64 : 1 / 32;
            const start = model.state();
            const frame = i !== 0 && i !== 6;
            const target = start.time + dt * factor;
            const stiffness = i >= 2 && i <= 5 ? (id === 3 ? 400 : 8000) : 10;
            const before = model.counts().total, steps = model.numSteps, terminations = model.numTerminated;
            const options = { ...control, stiffness };
            const report = frame ? model.doFrameDynamics(target, dt, "HHT", options) :
                model.doStepDynamics(dt, "HHT", options);
            const r = records.shift(), state = model.state(), now = model.counts().total;
            assert.equal(r.length, 46);
            assert.equal(report.iterations, now.iterations - before.iterations);
            assert.equal(report.solveCalls, now.solveCalls - before.solveCalls);
            assert.equal(report.setupCalls, now.setupCalls - before.setupCalls);
            assert.equal(report.terminated, model.numTerminated - terminations);
            assert.equal(report.lastStep, model.stepSize);
            assert.equal(report.steps, model.numSteps - steps);
            if (report.steps === 0) {
                assert.deepEqual(state, start);
                assert.deepEqual(report.control, control);
            }
            control = report.control;
            assert.deepEqual(r.slice(0, 18), [+(joint === "mate"), id, i, +frame, target, dt, stiffness,
                state.time, model.stepSize, model.numSteps, control.stepSize, control.successfulSteps,
                report.accepted, report.rejected, now.iterations, now.setupCalls, now.solveCalls, model.numTerminated]);
            const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
            const fields = [...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration),
                ...state.multipliers];
            fields.forEach((x, n) => assert.ok(Math.abs(x - r[18 + n]) < (n < 12 ? 2e-12 : 1e-9),
                `case ${id} ${joint} frame ${i} field ${n} ${x} vs ${r[18 + n]}`));
            [report.steps, report.accepted, report.rejected, report.terminated, +(frame && report.steps && state.time > target)]
                .forEach((n, idx) => totals[idx] += n);
        }
    }
}
assert.equal(records.length, 0);
assert.deepEqual(totals, [176, 542, 26, 44, 14]);
const model = await setup("mate", "AUTOMATIC");
const control = { maxAttempts: 1, stepSize: 1 / 64 };
const snapshot = () => [model.state(), model.counts(), model.stepSize, model.numSteps, model.numTerminated];
const before = snapshot();
// The final 1.25 nominal steps require two internal steps.
assert.throws(() => model.doFrameDynamics(2.25 / 64, 1 / 64, "HHT", control), RangeError);
for (const bad of [{ maxAttempts: 0 }, { maxIterations: 257 }, { minStep: 0 }, { relativeTolerance: NaN },
    { successfulSteps: -1 }, { successfulSteps: 2 ** 32 }, { stepSize: -1 }, { maxAttempts: 1.5 },
    { policy: { enabled: 2 } }, { policy: { increaseFactor: 0 } }, { beta: 1 }])
    assert.throws(() => model.doFrameDynamics(-1, 1 / 64, "HHT", bad), RangeError);
assert.deepEqual(snapshot(), before);
assert.equal(model.doStepDynamics(1 / 64, "HHT", control).setupCalls, 1);
console.log("HHT dynamics matched 104 C++ requests spanning 542 internal steps and 26 retries");
