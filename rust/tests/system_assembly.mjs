// C++ ChSystem::DoAssembly reference from slider-assembly.sh BUILD OUT --system-assembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("system-assembly.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const flags = ["NOT_CONVERGED", "SUCCESS", "ABSTOL_RESIDUAL", "RELTOL_UPDATE", "ABSTOL_UPDATE", "ACCELERATION_INACCURATE"];
const levels = ["POSITION", "VELOCITY", "POSITION_VELOCITY", "ACCELERATION",
    "POSITION_ACCELERATION", "VELOCITY_ACCELERATION", "FULL"];

async function predictor(scenario, joint) {
    const model = await createSliderAssembly(source,
        { joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
    const method = scenario === 0 ? "EULER_EXPLICIT_II" : "HEUN";
    const count = scenario === 0 ? 1 : scenario === 1 ? 6 : 12;
    for (let i = 0; i < count; i++)
        model.stepExplicit(1 / 128, method, { penalty: { stiffness: 1000, damping: 3.5 } });
    return model;
}


let inaccurate = 0, outOfPlane = 0;
for (let scenario = 0; scenario < 5; scenario++) {
    const options = scenario === 2 ? {
        maxIterations: 1, absoluteToleranceResidual: 1e-11,
        absoluteToleranceUpdate: 0, relativeToleranceUpdate: 0
    } : {};
    if (scenario >= 3) options.solver = { maxIterations: scenario === 3 ? 2 : 7, omega: 0.95, sharpness: 0.9 };
    if (scenario === 4) options.accelerationTolerance = 0.01;
    for (const [idx, level] of levels.entries()) {
        const action = idx === 6 ? 65535 : idx + 1;
        for (const joint of ["lock", "mate"]) {
            const r = records.shift();
            assert.equal(r.length, 42);
            const model = await predictor(scenario, joint);
            const before = model.state();
            const result = model.doAssembly(joint === "lock" ? level : action, options);
            const state = model.state();
            const counts = model.counts().step;
            assert.equal(state.time, before.time);
            assert.equal(counts.solveCalls, result.solveCalls);
            assert.equal(counts.iterations, result.positionSolves);
            if (result.exitFlag === "ACCELERATION_INACCURATE") inaccurate++;
            assert.deepEqual(r.slice(0, 9), [+(joint === "mate"), scenario, action,
                options.solver?.maxIterations ?? 0, result.accelerationTolerance, flags.indexOf(result.exitFlag),
                state.time, result.solveCalls, counts.setupCalls]);
            const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
            const fields = [result.modelSize, result.positionResidual, result.velocityResidual, result.accelerationError,
                ...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration), ...state.multipliers];
            // The full C++ ratio includes discarded out-of-plane rows.
            // Keep both ratios in the trace and verify all planar rows.
            if (Math.abs(r[11] - r[41]) > 5e-8) {
                outOfPlane++;
                assert.equal(scenario, 1);
                assert.ok(action === 3 || action === 65535);
                assert.equal(r[11], 1);
                assert.ok(r[41] < 1e-13);
            } else assert.ok(Math.abs(result.velocityResidual - r[11]) < 5e-8);
            fields.forEach((x, i) => {
                const y = i === 2 ? r[41] : r[9 + i];
                assert.ok(Math.abs(x - y) < (i < 16 ? 2e-11 : 1e-9),
                    `scenario ${scenario} ${level} ${joint} field ${i} ${x} vs ${y}`);
            });
            if (!(action & 1)) assert.deepEqual(state.position, before.position);
            if (!(action & 2)) assert.deepEqual(state.velocity, before.velocity);
            if (!(action & 4)) assert.deepEqual(state.multipliers, before.multipliers);
        }
    }
}
assert.equal(records.length, 0);
assert.equal(inaccurate, 4);
assert.equal(outOfPlane, 4);

const model = await predictor(2, "lock");
const before = model.state(), counts = model.counts();
for (const options of [{ dt: 1 }, { maxIterations: 0 }, { maxIterations: 257 }, { accelerationTolerance: NaN },
    { accelerationTolerance: -1 }, { solver: { maxIterations: 0 } }, { solver: { omega: 2 } }, { solver: 3 }])
    assert.throws(() => model.doAssembly("FULL", options), RangeError);
assert.deepEqual(model.state(), before);
assert.deepEqual(model.counts(), counts);
const reduced = await createSliderPendulum(source);
const result = reduced.doAssembly();
assert.equal(result.exitFlag, "ABSTOL_RESIDUAL");
assert.equal(result.modelSize, 0.5);
assert.ok(Math.abs(reduced.state().acceleration[2] + 2) < 1e-13);
assert.ok(result.accelerationError < 1e-13);
console.log("ChSystem assembly matched 70 C++ states including four inaccurate accelerations");
