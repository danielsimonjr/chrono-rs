// C++ ChSystem kinematics reference from slider-assembly.sh BUILD OUT --kinematics.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("system-kinematics.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const flags = ["NOT_CONVERGED", "SUCCESS", "ABSTOL_RESIDUAL", "RELTOL_UPDATE", "ABSTOL_UPDATE", "ACCELERATION_INACCURATE"];

async function predictor(joint) {
    const model = await createSliderAssembly(source,
        { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
    const method = "HEUN";
    const count = 12;
    for (let i = 0; i < count; i++)
        model.stepExplicit(1 / 128, method, { penalty: { stiffness: 1000, damping: 3.5 } });
    return model;
}


let steps = 0, stopped = 0, inaccurate = 0, adjusted = 0, noops = 0;
for (let scenario = 0; scenario < 4; scenario++) {
    const sweeps = scenario === 2 ? 2 : scenario === 3 ? 7 : 0;
    const options = sweeps ? { solver: { maxIterations: sweeps, omega: 0.95, sharpness: 0.9 } } : {};
    for (const joint of ["lock", "mate"]) {
        const model = await predictor(joint);
        const last = scenario === 0 ? 5 : 10;
        for (let index = 0; index <= last; index++) {
            const r = records.shift();
            assert.equal(r.length, 40);
            const before = model.state(), counts = model.counts();
            const op = index === last ? 2 : +(scenario !== 0);
            const dt = op === 2 ? 1 / 128 : op === 1 ? 1 / 64 : [1 / 128, 1 / 64, 1 / 32, -1 / 64, 1 / 128][index];
            const target = before.time + dt * (op === 1 ? [3.25, 0.5, 1, 1.25, 1.5, 2.5, 5.25, 0, -0.25, 1e-12][index] : 1);
            assert.deepEqual(r.slice(0, 7), [+(joint === "mate"), scenario, index, op, sweeps, target, dt]);
            if (op === 2) {
                assert.equal(model.stepExplicit(dt).solveCalls, r[10]);
                assert.notDeepEqual(model.state().position, before.position);
            } else {
                const result = op === 0 ? model.doStepKinematics(dt, options) : model.doFrameKinematics(target, dt, options);
                assert.equal(flags.indexOf(result.exitFlag), r[7]);
                assert.equal(result.lastStep, r[9]);
                if (result.last) {
                    const early = result.exitFlag === "NOT_CONVERGED";
                    assert.equal(result.steps, op === 0 || early ? 1 : [3, 1, 1, 1, 2, 3, 5][index]);
                    assert.equal(result.last.solveCalls, r[10]);
                    assert.ok(Math.abs(result.last.accelerationError - r[11]) < 2e-10);
                    assert.equal(result.solveCalls, model.counts().step.solveCalls);
                    assert.equal(result.positionSolves, model.counts().step.iterations);
                    steps += result.steps;
                    stopped += +early;
                    inaccurate += +(result.exitFlag === "ACCELERATION_INACCURATE");
                    adjusted += +(result.lastStep !== dt);
                } else {
                    assert.equal(result.steps, 0);
                    assert.equal(result.exitFlag, "SUCCESS");
                    assert.deepEqual(model.state(), before);
                    assert.deepEqual(model.counts(), counts);
                    noops++;
                }
            }
            const state = model.state();
            assert.equal(state.time, r[8]);
            const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
            const fields = [...planar(state.position), ...planar(state.velocity),
                ...planar(state.acceleration), ...state.multipliers];
            fields.forEach((x, i) => assert.ok(Math.abs(x - r[12 + i]) < (i < 12 ? 2e-12 : 2e-9),
                `scenario ${scenario} ${joint} index ${index} field ${i} ${x} vs ${r[12 + i]}`));
        }
    }
}
assert.equal(records.length, 0);
assert.deepEqual([steps, stopped, inaccurate, adjusted, noops], [102, 2, 26, 34, 18]);

const model = await predictor("lock");
const before = model.state(), counts = model.counts();
for (const [target, step] of [[1, 0], [1, -1], [1, Infinity], [NaN, 0.1], [10, 1e-8]])
    assert.throws(() => model.doFrameKinematics(target, step), RangeError);
for (const options of [{ accelerationTolerance: -1 }, { maxIterations: 1 },
    { solver: { omega: 0 } }, { solver: { maxIterations: 100000 } }])
    assert.throws(() => model.doFrameKinematics(5, 1 / 64, options), RangeError);
assert.throws(() => model.doStepKinematics(1e-30), RangeError);
assert.deepEqual(model.state(), before);
assert.deepEqual(model.counts(), counts);

const reduced = await createSliderPendulum(source);
const initial = reduced.state();
assert.equal(reduced.doStepKinematics(0.125).steps, 1);
assert.equal(reduced.doFrameKinematics(0.75, 0.25).steps, 3);
assert.equal(reduced.state().time, 0.75);
assert.deepEqual(reduced.state().position, initial.position);
assert.ok(Math.abs(reduced.state().acceleration[2] + 2) < 1e-13);
console.log("Kinematics matched 102 C++ assemblies and eight dynamics restarts");
