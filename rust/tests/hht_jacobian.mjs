// Reproduce with src/tests/rust/slider-assembly.sh BUILD OUT --jacobian.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("slider-assembly-jacobian.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const modes = ["EVERY_ITERATION", "EVERY_STEP", "NEVER", "AUTOMATIC"];
const initial = { stateTolerance: 1e-8, multiplierTolerance: 1e-8, relativeTolerance: 1e-5 };
const setup = (joint, jacobianUpdate) => createSliderAssembly(source,
    { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true, jacobianUpdate });
const totals = [0, 0, 0, 0, 0];
for (let scenario = 1; scenario <= 5; scenario++) {
    for (const joint of ["lock", "mate"]) {
        const model = await setup(joint);
        const enabled = scenario === 3 || scenario === 4;
        const maxIterations = enabled ? 6 : scenario === 5 ? 7 : 4;
        let control = { ...initial, maxIterations, policy: { enabled } };
        for (let frame = 1; frame <= 16; frame++) {
            const idx = scenario === 5 ? (frame <= 2 ? 0 : frame <= 6 ? 3 : frame <= 10 ? 2 : frame <= 14 ? 3 : 1)
                : scenario % 2 ? 3 : 2;
            model.setJacobianUpdate(modes[idx]);
            const modified = (scenario === 2 && frame === 5) || (scenario === 5 && frame === 13);
            if (modified) model.forceSetup();
            const stiffness = frame >= 7 && frame <= 11 ? (enabled ? 8000 : 400) : 10;
            if (scenario === 3 && frame === 7) {
                // Fail before and after the refresh and after one accepted
                // substep. A subsequent retry must still start stale.
                const snapshot = () => [model.state(), model.counts(), model.numTerminated, model.convergence()];
                const before = snapshot();
                for (const maxAttempts of [1, 2, 4]) {
                    assert.throws(() => model.stepControlled(1 / 64, { ...control, stiffness, maxAttempts }), RangeError);
                    assert.deepEqual(snapshot(), before);
                }
            }
            control = model.stepControlled(1 / 64, { ...control, stiffness });
            const { accepted, rejected, iterations, substeps, terminated } = control;
            const { jacobianUpdate, step, total } = model.counts();
            assert.equal(jacobianUpdate, modes[idx]);
            assert.equal(accepted, substeps.length);
            assert.equal(iterations, step.iterations);
            assert.deepEqual(model.state(), substeps.at(-1));
            [accepted, rejected, iterations, step.setupCalls, terminated].forEach((v, i) => totals[i] += v);
            for (const state of substeps) {
                const r = records.shift();
                assert.equal(r.length, 69);
                assert.deepEqual(r.slice(0, 12), [+(joint === "mate"), 64, 0.025, model.removedConstraints, frame,
                    stiffness, control.stepSize, control.successfulSteps, accepted, rejected, iterations, state.time]);
                assert.deepEqual(r.slice(58), [step.setupCalls, step.solveCalls, total.iterations, total.setupCalls,
                    total.solveCalls, scenario, idx, +enabled, maxIterations, +modified, model.numTerminated]);
                const fields = [...state.position, ...state.velocity, ...state.acceleration, ...state.multipliers];
                fields.forEach((x, i) => {
                    const y = r[12 + i];
                    assert.ok(Math.abs(x - y) < (i < 24 ? 2e-12 : 2e-9),
                        `case ${scenario} ${joint} frame ${frame} field ${i}: ${x} vs ${y}`);
                });
            }
        }
    }
}
assert.equal(records.length, 0);
assert.deepEqual(totals, [280, 25, 1252, 61, 26]);

for (const jacobianUpdate of ["NEVER", "AUTOMATIC"]) {
    const model = await setup("mate", jacobianUpdate);
    const reduced = await createSliderPendulum(source);
    let control = { ...initial, maxIterations: 8 };
    for (let cycle = 0; cycle < 2; cycle++) {
        for (const setups of [1, 0]) {
            control = model.stepControlled(1 / 64, control);
            assert.equal(model.counts().step.setupCalls, setups);
        }
        for (let i = 0; i < 2; i++) {
            assert.equal(model.stepNewmark(1 / 64).setupCalls, 1);
            assert.equal(reduced.stepNewmark(1 / 64, { jacobianUpdate }).setupCalls, 1);
        }
    }
}
console.log("HHT matched 280 endpoints, 25 retries, 1252 solves and 61 setups");
