// CHRONO_IMPLICIT_REWRITE_DIR exports records for C++ reload via implicit-archive.sh.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSliderAssembly, createSliderPendulum, readImplicitArchive, writeImplicitArchive,
    readHhtArchive, readNewmarkArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await fixture("implicit-archive.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const methods = ["EULER_IMPLICIT", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED",
    "TRAPEZOIDAL", "TRAPEZOIDAL_LINEARIZED"];
const cases = [0, 0, 1, 1, 2, 2, 0, 1, 3, 3, 4, 4, 3, 3];
for (let id = 0; id < cases.length; id++) {
    const name = `implicit-archive-${id}.json`;
    const text = await fixture(name);
    const a = await readImplicitArchive(module, text);
    const kind = cases[id];
    assert.equal(a.timestepperType, methods[kind]);
    assert.equal(a.objectId, id % 2 ? 1000000001 : null);
    const rewrite = await writeImplicitArchive(module, a);
    assert.deepEqual(await readImplicitArchive(module, rewrite), a);
    await assert.rejects(readHhtArchive(module, text), RangeError);
    await assert.rejects(readNewmarkArchive(module, text), RangeError);
    if (process.env.CHRONO_IMPLICIT_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_IMPLICIT_REWRITE_DIR, name), rewrite);
    if (id === 1) {
        for (const [from, to] of [
            ["ChTimestepperEulerImplicit", "ChTimestepperHHT"], ["1000000001", "0"],
            ['"_version":1', '"_version":0'], ['"max_iters":8', '"max_iters":0'],
            ['"reltol"', '"alpha":0,"reltol"'], ['"reltol"', '"reltol":1,"reltol"'],
            ["abstolL", "abstol"],
        ]) {
            const bad = rewrite.replace(from, to);
            assert.notEqual(bad, rewrite);
            await assert.rejects(readImplicitArchive(module, bad), RangeError);
        }
        for (const edit of [{ maxRecoverySpeed: 0.01 }, { maxIterations: 0 }, { relativeTolerance: NaN },
            { acceptTerminated: false }, { jacobianUpdate: "EVERY_STEP" }])
            await assert.rejects(writeImplicitArchive(module, { ...a, options: { ...a.options, ...edit } }), RangeError);
        await assert.rejects(writeImplicitArchive(module, { ...a, timestepperType: "NEWMARK" }), RangeError);
    }
    const model = await createSliderAssembly(module, { joint: id % 2 ? "mate" : "lock",
        amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
    assert.equal(model.removedConstraints, 1);
    const maxRecoverySpeed = id === 7 ? 1e-6 : 0.6;
    for (let frame = 1; frame <= 24; frame++) {
        const r = rows.shift();
        assert.equal(r.length, 45);
        const stiffness = frame >= 7 && frame <= 14 ? 400 : 10;
        const prev = model.numTerminated;
        const report = model.stepImplicit(1 / 64, a.timestepperType, { ...a.options, stiffness, maxRecoverySpeed });
        const { step, total } = model.counts();
        assert.equal(report.terminated, model.numTerminated > prev);
        assert.deepEqual(step, { iterations: report.iterations, setupCalls: report.setupCalls,
            solveCalls: report.solveCalls });
        const state = model.state();
        assert.deepEqual(r.slice(0, 13), [id, frame, kind, maxRecoverySpeed, a.options.maxIterations,
            step.iterations, step.setupCalls, step.solveCalls, total.iterations, total.setupCalls,
            total.solveCalls, model.numTerminated, state.time]);
        const planar = v => [v[0], v[6], v[7], v[11]];
        const fields = [...planar(state.position), ...planar(state.velocity), ...planar(state.acceleration),
            ...state.multipliers, ...report.multipliers];
        assert.equal(fields.length, 32);
        fields.forEach((x, i) => {
            const y = r[13 + i];
            assert.ok(Math.abs(x - y) < (i < 8 ? 2e-12 : 2e-10), `case ${id} frame ${frame} field ${i}: ${x} vs ${y}`);
        });
    }
    const snapshot = () => [model.state(), model.counts(), model.numTerminated];
    const before = snapshot();
    for (const options of [{ maxIterations: 1, acceptTerminated: false }, { maxIterations: 257 },
        { maxRecoverySpeed: -1 }, { stateTolerance: NaN }, { acceptTerminated: 1 }, { gamma: 0.6 }]) {
        assert.throws(() => model.stepImplicit(1 / 64, methods[0], options), RangeError);
        assert.deepEqual(snapshot(), before);
    }
}
assert.equal(rows.length, 0);

const pendulum = await createSliderPendulum(module, { gravity: 0 });
assert.equal(pendulum.stepImplicit(0.01).setupCalls, 0);
assert.throws(() => pendulum.stepImplicit(0.01, "NEWMARK"), RangeError);
assert.equal(pendulum.state().time, 0.01);
const slider = await createSliderPendulum(module);
const report = slider.stepImplicit(0.01, methods[2], { maxRecoverySpeed: null });
assert.equal(report.iterations, 1);
assert.equal(report.setupCalls, 2);
assert.equal(report.solveCalls, 2);
assert.equal(report.multipliers.length, 2);
assert.notDeepEqual(report.multipliers, slider.state().multipliers);
assert.ok(slider.state().drift < 1e-10);
assert.equal(pendulum.stepImplicit(0.01, methods[3]).iterations, 0);
assert.equal(pendulum.stepImplicit(0.01, methods[4]).iterations, 1);
const before = slider.state();
assert.throws(() => slider.stepImplicit(0.01, methods[3], {
    maxIterations: 1, acceptTerminated: false,
}), RangeError);
assert.deepEqual(slider.state(), before);
const linear = slider.stepImplicit(0.01, methods[4], { maxIterations: 1, acceptTerminated: false });
assert.equal(linear.terminated, false);
assert.deepEqual(linear.multipliers, slider.state().multipliers);
console.log("Implicit Euler and trapezoidal C++ archives and 336 constrained steps passed");
