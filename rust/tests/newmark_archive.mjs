// Set CHRONO_NEWMARK_REWRITE_DIR to export JSON for C++ reload.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSliderAssembly, createSliderPendulum, createDynamics, newmarkParameters,
    readNewmarkArchive, writeNewmarkArchive, readHhtArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const table = async name => (await fixture(name)).trim().split("\n").map(line => line.split(",").map(Number));
const rows = await table("newmark-archive.csv");
const linear = await table("newmark-linear.csv");
assert.equal(rows.length, 168);
assert.equal(linear.length, 256);
assert.deepEqual(await newmarkParameters(module), { gamma: 0.6, beta: 0.3 });
for (const bad of [NaN, Infinity, -Infinity, "0.5"])
    await assert.rejects(newmarkParameters(module, bad, 0.3), RangeError);

// One unit-length beam with only the axial mode excited, matching the
// C++ scalar oscillator mass 2, stiffness 3.5 and viscous coefficient 0.25.
const beam = await createDynamics(module, {
    nodes: [{ position: [0, 0, 0], fixed: true }, { position: [1, 0, 0] }],
    beams: [{ a: 0, b: 1, up: [0, 1, 0], ea: 3.5, gj: 10, eiy: 10, eiz: 10,
        massPerLength: 6, polarInertiaPerLength: 1 }],
});
const axial = x => [x, 0, 0, 0, 0, 0];
for (let id = 0; id < 8; ++id) {
    const name = `newmark-archive-${id}.json`;
    const text = await fixture(name);
    const a = await readNewmarkArchive(module, text);
    const { gamma, beta } = a.options;
    assert.equal(a.timestepperType, "NEWMARK");
    assert.equal(a.objectId, id % 2 ? 1000000001 : null);
    const parameters = await newmarkParameters(module,
        [0.6, 0.5, 0.2, 1.4, 0.9, 0.5, 0.75, 0.6][id], [0.3, 0.25, 1 / 6, 2, -0.1, 0.25, 0.45, 0.3][id]);
    assert.deepEqual(parameters, { gamma, beta });
    const rewrite = await writeNewmarkArchive(module, a);
    assert.deepEqual(await readNewmarkArchive(module, rewrite), a);
    await assert.rejects(readHhtArchive(module, text), RangeError);
    if (process.env.CHRONO_NEWMARK_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_NEWMARK_REWRITE_DIR, name), rewrite);
    if (id === 1) {
        for (const [from, to] of [
            ["ChTimestepperNewmark", "ChTimestepperHHT"], ["1000000001", "0"],
            ['"_version":1', '"_version":0'], ['"max_iters":8', '"max_iters":0'],
            ['"beta":0.25', '"beta":2'], ['"gamma":0.5', '"gamma":0.49'],
            ['"reltol"', '"alpha":0,"reltol"'], ['"reltol"', '"reltol":1,"reltol"'],
        ]) {
            const invalid = rewrite.replace(from, to);
            assert.notEqual(invalid, rewrite);
            await assert.rejects(readNewmarkArchive(module, invalid), RangeError);
        }
        for (const edit of [{ gamma: 0.3 }, { beta: -1 }, { maxIterations: 0 }, { relativeTolerance: NaN },
            { acceptTerminated: false }, { jacobianUpdate: "EVERY_STEP" }])
            await assert.rejects(writeNewmarkArchive(module, { ...a, options: { ...a.options, ...edit } }), RangeError);
    }
    beam.initialize({ dt: 1 / 32, alpha: 0.125, newmark: parameters,
        displacement: axial(0.25), velocity: axial(-1.2), load: axial(1) });
    for (let i = 1; i <= 32; i++) {
        const r = linear.shift();
        beam.step(axial(r[3]));
        const s = beam.state();
        assert.deepEqual(r.slice(0, 3), [id, i, s.time]);
        [s.displacement[0], s.velocity[0], s.acceleration[0]].forEach((x, j) =>
            assert.ok(Math.abs(x - r[4 + j]) < 2e-13, `case ${id} frame ${i} value ${x} vs ${r[4 + j]}`));
    }
    if (beta === 0) continue;
    // Newmark resets Setup each call. The C++ generator verifies the two
    // additional policies against the same EVERY_STEP reference.
    const create = jacobianUpdate => createSliderAssembly(module,
        { joint: id % 2 ? "mate" : "lock", jacobianUpdate });
    const others = [await create("NEVER"), await create("AUTOMATIC")];
    for (const refresh of [false, true]) {
        const model = await create(refresh ? "EVERY_ITERATION" : "EVERY_STEP");
        for (let frame = 1; frame <= 12; frame++) {
            const r = rows.shift();
            const stiffness = frame >= 5 && frame <= 8 ? 8000 : 10;
            const report = model.stepNewmark(1 / 64, { ...a.options, stiffness });
            const { step, total } = model.counts();
            if (!refresh) {
                for (const other of others) {
                    assert.deepEqual(other.stepNewmark(1 / 64, { ...a.options, stiffness }), report);
                    assert.deepEqual(other.state(), model.state());
                    assert.deepEqual(other.counts().total, total);
                }
            }
            assert.equal(report.terminated, report.dynamicsResidual >= a.options.stateTolerance
                || report.constraintViolation >= a.options.stateTolerance);
            assert.deepEqual(step, { iterations: report.iterations, setupCalls: report.setupCalls,
                solveCalls: report.solveCalls });
            const s = model.state();
            assert.deepEqual(r.slice(0, 16), [id, frame, r[2], r[3], gamma, beta, +refresh,
                a.options.maxIterations, step.iterations, step.setupCalls, step.solveCalls,
                total.iterations, total.setupCalls, total.solveCalls, model.numTerminated, s.time]);
            const planar = v => [v[0], v[6], v[7], v[11]];
            const fields = [...planar(s.position), ...planar(s.velocity), ...planar(s.acceleration), ...s.multipliers];
            fields.forEach((x, i) => {
                const y = r[16 + i];
                // Linear acceleration amplifies high-frequency constraint error.
                const limit = i < 4 ? 2e-12 : id === 2 ? 1e-8 * Math.max(1, Math.abs(y)) : i < 8 ? 2e-12 : 2e-9;
                assert.ok(Math.abs(x - y) < limit, `case ${id} frame ${frame} field ${i}: ${x} vs ${y}`);
            });
        }
    }
}
assert.equal(rows.length + linear.length, 0);
const stationary = await createSliderPendulum(module, { gravity: 0 });
assert.deepEqual(stationary.stepNewmark(0.01),
    { iterations: 0, setupCalls: 0, solveCalls: 0, terminated: false, dynamicsResidual: 0, constraintViolation: 0 });
for (const model of [await createSliderPendulum(module), await createSliderAssembly(module)]) {
    model.stepNewmark(1 / 64);
    const before = model.state(), counts = model.counts?.();
    for (const bad of [{ beta: 0 }, { gamma: 0.49 }, { maxIterations: 0 }, { stateTolerance: 0 },
        { maxIterations: 1, acceptTerminated: false }, { jacobianUpdate: "invalid" },
        { relativeTolerance: NaN }, { policy: {} }, { acceptTerminated: 1 }]) {
        assert.throws(() => model.stepNewmark(1 / 64, { stiffness: 8000, ...bad }), RangeError);
        assert.deepEqual(model.state(), before);
        assert.deepEqual(model.counts?.(), counts);
    }
}
for (const bad of [{ newmark: { gamma: 2 } }, { newmark: {}, hhtAlpha: -0.2 }, { newmark: { beta: Infinity } }])
    assert.throws(() => beam.initialize({ dt: 0.01, ...bad }), RangeError);

const reduced = await table("newmark-slider.csv");
for (const gamma of [0.6, 0.5]) {
    const model = await createSliderPendulum(module);
    let terminated = 0;
    for (let frame = 1; frame <= 16; frame++) {
        const r = reduced.shift();
        const report = model.stepNewmark(1 / 64, {
            stiffness: frame >= 5 && frame <= 8 ? 8000 : 10, gamma, beta: gamma * 0.5,
            stateTolerance: 1e-8, multiplierTolerance: 2e-8, maxIterations: 8, jacobianUpdate: "EVERY_ITERATION",
        });
        const s = model.state();
        terminated += +report.terminated;
        assert.equal(r.length, 21);
        assert.deepEqual(r.slice(0, 4), [gamma, frame, report.iterations, terminated]);
        assert.equal(s.time, r[6]);
        assert.ok(Math.abs(report.dynamicsResidual - r[4]) < 2e-9);
        assert.ok(Math.abs(report.constraintViolation - r[5]) < 2e-14);
        const fields = [...s.position, ...s.velocity, ...s.acceleration, ...s.multipliers];
        fields.forEach((x, i) => assert.ok(Math.abs(x - r[7 + i]) < (i < 8 ? 2e-12 : 2e-9)));
    }
}
assert.equal(reduced.length, 0);
