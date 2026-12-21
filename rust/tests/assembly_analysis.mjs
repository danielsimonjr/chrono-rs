// C++ ChAssemblyAnalysis reference from slider-assembly.sh BUILD OUT --assembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("assembly-analysis.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const flags = ["NOT_CONVERGED", "SUCCESS", "ABSTOL_RESIDUAL", "RELTOL_UPDATE", "ABSTOL_UPDATE"];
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

for (let scenario = 0; scenario < 5; scenario++) {
    const options = scenario === 0 ? {} : { dt: 1 / 1024 };
    if (scenario >= 2) Object.assign(options, {
        maxIterations: scenario === 2 ? 1 : 8, biasInterval: 1 / 4096,
        absoluteToleranceResidual: 1e-11, absoluteToleranceUpdate: scenario === 4 ? 0.1 : 0,
        relativeToleranceUpdate: 0,
    });
    for (const [idx, level] of levels.entries()) {
        const action = idx === 6 ? 65535 : idx + 1;
        for (const joint of ["lock", "mate"]) {
            const r = records.shift();
            assert.equal(r.length, 54);
            const model = await predictor(scenario, joint);
            const before = model.state();
            const report = model.assemble(joint === "lock" ? level : action, options);
            const state = model.state();
            const counts = model.counts().step;
            assert.equal(state.time, before.time);
            assert.equal(counts.solveCalls, report.solveCalls);
            assert.equal(counts.iterations, report.positionSolves);
            const cfg = report.settings;
            assert.deepEqual(r.slice(0, 16), [+(joint === "mate"), scenario, action, cfg.dt,
                cfg.maxIterations, cfg.biasInterval, cfg.absoluteToleranceResidual, cfg.absoluteToleranceUpdate,
                cfg.relativeToleranceUpdate, flags.indexOf(report.exitFlag), state.time, report.lastIterations,
                report.lastResidualNorm, report.lastUpdateNorm, report.solveCalls, counts.setupCalls]);
            const planar = v => [v[0], v[1], v[5], v[6], v[7], v[11]];
            const fields = [...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration),
                ...state.multipliers, ...report.multipliers];
            fields.forEach((x, i) => assert.ok(Math.abs(x - r[16 + i]) < (i < 12 ? 2e-12 : 1e-9),
                `scenario ${scenario} ${level} ${joint} field ${i} ${x} vs ${r[16 + i]}`));
            if (!(action & 1)) assert.deepEqual(state.position, before.position);
            if (!(action & 2)) assert.deepEqual(state.velocity, before.velocity);
            if (!(action & 4)) assert.deepEqual(state.multipliers, before.multipliers);
        }
    }
}
assert.equal(records.length, 0);

const model = await predictor(2, "lock");
const before = model.state(), counts = model.counts();
for (const options of [{ dt: 0 }, { dt: NaN }, { maxIterations: 0 }, { maxIterations: 257 },
    { absoluteToleranceResidual: -1 }, { relativeToleranceUpdate: -1 }, { biasInterval: Number.MAX_VALUE },
    { absoluteToleranceUpdate: Infinity }, { tolerance: 1e-8 }])
    assert.throws(() => model.assemble("FULL", options), RangeError);
for (const action of [0, 8, 65536, 1.25, "INVALID", null])
    assert.throws(() => model.assemble(action), RangeError);
assert.deepEqual(model.state(), before);
assert.deepEqual(model.counts(), counts);
const reduced = await createSliderPendulum(source);
assert.equal(reduced.assemble().exitFlag, "ABSTOL_RESIDUAL");
assert.ok(Math.abs(reduced.state().acceleration[2] + 2) < 1e-13);
assert.equal(reduced.assemble(7).multipliers.length, 2);
console.log("Assembly analysis matched all seven levels in 70 C++ runs");
