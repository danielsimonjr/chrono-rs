// Original ChSystemNSC trace from slider-assembly.sh BUILD OUT --relaxing.
import { methods, methodSettings } from "./common/slider_dynamics.mjs";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("static-relaxing.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const setup = joint => createSliderAssembly(source,
    { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
const requests = [-1, 1, -1, 4, -1, 10, 3, -1, 0, -1];
let total = 0;
for (const [id, method] of [...methods, "HHT"].entries()) {
    for (const joint of ["lock", "mate"]) {
        const model = await setup(joint);
        let settings = id === 14 ? {
            stateTolerance: 1e-8, multiplierTolerance: 1e-8, relativeTolerance: 1e-5,
        } : methodSettings(id);
        for (const [i, iterations] of requests.entries()) {
            const dt = i >= 5 ? 1 / 256 : 1 / 128;
            const start = model.state();
            const before = model.counts().total, steps = model.numSteps;
            const stiffness = i >= 3 && i <= 5 ? 400 : 10;
            const options = { ...settings, stiffness };
            const report = iterations < 0 ? model.doStepDynamics(dt, method, options) :
                model.doStaticRelaxing(dt, iterations, method, options);
            const r = records.shift(), state = model.state(), step = model.counts().step, now = model.counts().total;
            assert.equal(r.length, 41);
            assert.equal(report.iterations, now.iterations - before.iterations);
            assert.equal(report.solveCalls, now.solveCalls - before.solveCalls);
            assert.equal(report.setupCalls, now.setupCalls - before.setupCalls);
            assert.equal(report.lastStep, model.stepSize);
            assert.equal(report.steps, model.numSteps - steps);
            total += report.steps;
            if (id === 14) settings = report.control;
            assert.deepEqual(r.slice(0, 13), [+(joint === "mate"), id, i, iterations, dt, stiffness,
                state.time, model.stepSize, model.numSteps, step.solveCalls, step.setupCalls,
                settings.stepSize ?? 0, settings.successfulSteps ?? 0]);
            if (iterations >= 0) {
                assert.equal(state.time, start.time);
                assert.ok([...state.velocity, ...state.acceleration].every(v => v === 0));
            }
            if (iterations === 0) {
                assert.deepEqual(state.position, start.position);
                assert.deepEqual(state.multipliers, start.multipliers);
            }
            const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
            const fields = [...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration),
                ...state.multipliers];
            fields.forEach((x, n) => assert.ok(Math.abs(x - r[13 + n]) < (n < 12 ? 2e-12 : n < 18 ? 1e-9 : 2e-9),
                `case ${id} ${joint} frame ${i} field ${n} ${x} vs ${r[13 + n]}`));
        }
    }
}
assert.equal(records.length, 0);
assert.equal(total, 899);
const model = await setup("mate");
model.doStepDynamics(1 / 64);
const snapshot = () => [model.state(), model.counts(), model.stepSize, model.numSteps];
const before = snapshot();
for (const [dt, n] of [[1, 1001], [0, 4], [Number.MAX_VALUE, 2], [1, -1], [1, 1.5], [1, NaN]])
    assert.throws(() => model.doStaticRelaxing(dt, n), RangeError);
assert.throws(() => model.doStaticRelaxing(1 / 64, 4, "HHT", { maxAttempts: 1 }), RangeError);
assert.deepEqual(snapshot(), before);
const report = model.doStaticRelaxing(1 / 64);
assert.equal(report.steps, 13);
console.log("Static relaxation matched 300 C++ states including zero iterations and dynamics restarts");
