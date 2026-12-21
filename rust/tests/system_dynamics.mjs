// Original ChSystemNSC trace from slider-assembly.sh BUILD OUT --dynamics.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("system-dynamics.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const setup = joint => createSliderAssembly(source,
    { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
const methods = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT", "RUNGE_KUTTA",
    "HEUN", "LEAPFROG", "EULER_IMPLICIT", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED",
    "TRAPEZOIDAL", "TRAPEZOIDAL_LINEARIZED", "NEWMARK", "HEUN", "RUNGE_KUTTA"];
const factors = [1, 3.25, 0.5, 1.25, 1.5, 2.5, 0, -0.25, 1e-12, 1, 4.25];
let total = 0;
for (const [id, method] of methods.entries()) {
    const settings = id >= 6 && id <= 11 ? {
        maxIterations: 8, relativeTolerance: 1e-5, stateTolerance: 1e-8, multiplierTolerance: 2e-8,
    } : {};
    if (id === 11) Object.assign(settings, { gamma: 0.55, beta: 0.275 });
    if (id === 12) settings.penalty = { damping: 3.5 };
    if (id === 13) settings.projection = { stabilization: 0.75, maxRecoverySpeed: 0.5, solver: { maxIterations: 6 } };
    for (const joint of ["lock", "mate"]) {
        const model = await setup(joint);
        assert.equal(model.stepSize, 0.04);
        assert.equal(model.numSteps, 0);
        for (const [i, factor] of factors.entries()) {
            const dt = i >= 5 ? 1 / 256 : 1 / 128;
            const start = model.state();
            const frame = i !== 0 && i !== 9;
            const target = start.time + dt * factor;
            const stiffness = i >= 3 && i <= 5 ? 400 : 10;
            if (i === 4) model.resetNumSteps();
            const before = model.counts().total;
            const options = { ...settings, stiffness };
            const report = frame ? model.doFrameDynamics(target, dt, method, options) :
                model.doStepDynamics(dt, method, options);
            const r = records.shift(), state = model.state(), step = model.counts().step, now = model.counts().total;
            assert.equal(r.length, 40);
            assert.equal(report.iterations, now.iterations - before.iterations);
            assert.equal(report.solveCalls, now.solveCalls - before.solveCalls);
            assert.equal(report.setupCalls, now.setupCalls - before.setupCalls);
            assert.equal(report.lastStep, model.stepSize);
            assert.equal(report.steps, [1, 3, 1, 1, 2, 3, 0, 0, 0, 1, 4][i]);
            total += report.steps;
            assert.deepEqual(r.slice(0, 12), [+(joint === "mate"), id, i, +frame, target,
                dt, stiffness, state.time, model.stepSize, model.numSteps, step.solveCalls, step.setupCalls]);
            const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
            const fields = [...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration),
                ...state.multipliers];
            fields.forEach((x, n) => assert.ok(Math.abs(x - r[12 + n]) < (n < 12 ? 2e-12 : 1e-9),
                `case ${id} ${joint} frame ${i} field ${n} ${x} vs ${r[12 + n]}`));
            if (report.steps === 0) assert.deepEqual(state, start);
        }
    }
}
assert.equal(records.length, 0);
assert.equal(total, 448);
const model = await setup("lock");
model.doStepDynamics(1 / 128);
assert.equal(model.numSteps, 1);
model.doFrameKinematics(0.078125, 1 / 64);
assert.equal(model.numSteps, 1);
assert.equal(model.stepSize, 1 / 128);
model.resetNumSteps();
const before = model.state(), counters = model.counts();
for (const [target, step] of [[1, 0], [1, -0.25], [1, 1e-9], [NaN, 1], [1, Infinity]])
    assert.throws(() => model.doFrameDynamics(target, step), RangeError);
for (const [type, options] of [["NEWMARK", { beta: 0 }], ["HEUN", { projection: { solver: { warmStart: 1 } } }],
    ["HEUN", { projection: { solver: { maxIterations: 100000 } } }], ["HEUN", { beta: 0.5 }],
    ["TRAPEZOIDAL", { maxIterations: -1 }], ["UNKNOWN", {}]])
    assert.throws(() => model.doFrameDynamics(1, 1 / 64, type, options), RangeError);
assert.throws(() => model.doFrameDynamics(10, 1, "EULER_EXPLICIT_II", { stiffness: 1e200 }), RangeError);
assert.deepEqual(model.state(), before);
assert.deepEqual(model.counts(), counters);
assert.equal(model.numSteps, 0);
assert.equal(model.stepSize, 1 / 128);
console.log("Dynamics matched 308 C++ requests spanning 448 steps and 14 configurations");
