// Reproduce with src/tests/rust/slider-assembly.sh BUILD OUT --projected.
import assert from "node:assert/strict";
import { join } from "node:path";
import { readFile, writeFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum, readExplicitArchive,
    readProjectedExplicitArchive, writeProjectedExplicitArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = await table("projected-slider.csv");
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
                const [maxIterations, stabilization, maxRecoverySpeed] = frame <= 4 ? [1, 0.8, 0] :
                    frame <= 8 ? [3, 0.5, 0.0001] : [8, 0.9, 0.5];
                const solver = { maxIterations, tolerance: 1e-9, omega: 0.95, sharpness: 0.9 };
                const controls = frame <= 4 ? {} : { stabilization, maxRecoverySpeed };
                const report = model.stepProjected(1 / 128, method, { stiffness, penalty, solver, ...controls });
                assert.equal(report.timestepperType, "CUSTOM");
                assert.equal(report.iterations, model.counts().step.iterations);
                const state = model.state();
                assert.equal(report.solveCalls, model.counts().step.solveCalls);
                const r = rows.shift();
                assert.equal(r.length, 42);
                assert.deepEqual(r.slice(37, 41), [stabilization, maxRecoverySpeed, maxIterations, report.iterations]);
                assert.ok(Math.abs(report.maxViolation - r[41]) < 2e-12);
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

        }
    }
}
assert.equal(rows.length, 0);
for (const id of [0, 1]) {
    const name = `projected-archive-${id}.json`;
    const text = await readFile(new URL(name, import.meta.url), "utf8");
    const a = await readProjectedExplicitArchive(source, text);
    assert.deepEqual(a, { timestepperType: "CUSTOM", penaltyId: id ? 1000000001 : null,
        options: { penalty: id ? { stiffness: 123, damping: 1.5 } : null } });
    const json = await writeProjectedExplicitArchive(source, a);
    assert.deepEqual(await readProjectedExplicitArchive(source, json), a);
    await assert.rejects(readExplicitArchive(source, json), RangeError);
    for (const malformed of [json.replace("ChTimestepperExplicitProjected", "ChTimestepperLeapfrog"),
        json.replace('"c_penalty"', '"stabilization":0.75,"c_penalty"')]) {
        assert.notEqual(json, malformed);
        await assert.rejects(readProjectedExplicitArchive(source, malformed), RangeError);
    }
    for (const edit of [{ timestepperType: "LEAPFROG" }, { objectId: 1 }, { penaltyId: 0 },
        { options: { ...a.options, stabilization: 0.75 } }])
        await assert.rejects(writeProjectedExplicitArchive(source, { ...a, ...edit }), RangeError);
    if (process.env.CHRONO_PROJECTED_REWRITE_DIR)
        await writeFile(join(process.env.CHRONO_PROJECTED_REWRITE_DIR, name), json);
}

const a = await setup("lock"), b = await setup("lock");
const advance = model => model.stepProjected(1 / 128, "HEUN", { penalty: {}, solver: { warmStart: true } });
for (let i = 0; i < 4; i++) { advance(a); advance(b); }
for (const invalid of [{ stabilization: NaN }, { maxRecoverySpeed: -1 }, { stabilization: 1.01 },
    { solver: { maxIterations: 0 } }, { solver: { maxIterations: 100001 } }, { solver: { warmStart: 1 } },
    { solver: { omega: 2 } }, { solver: { typo: 0 } }, { penalty: { damping: -1 } }, { typo: 0 }])
    assert.throws(() => a.stepProjected(1 / 128, "HEUN", invalid), RangeError);
assert.throws(() => a.stepProjected(1e100, "HEUN", { stiffness: Number.MAX_VALUE, penalty: {} }), RangeError);
assert.deepEqual(a.state(), b.state());
assert.deepEqual(a.counts(), b.counts());
advance(a);
advance(b);
assert.deepEqual(a.state(), b.state());
const reduced = await createSliderPendulum(source);
assert.equal(reduced.stepProjected(1 / 128).solveCalls, 2);
assert.ok(Math.abs(reduced.state().acceleration[2] + 2) < 1e-13);
console.log("Projected slider matched 288 C++ frames, iteration counts and both wrapper records");
