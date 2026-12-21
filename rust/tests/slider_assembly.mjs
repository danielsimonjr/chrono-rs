// Actual full LinkLock and LinkMate assembly traces, with and without the
// moving anchor and an extra guide constraint removed before stepping.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const records = (await readFile(new URL("slider-assembly.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(records.length, 856);

const tolerances = { stateTolerance: 1e-8, multiplierTolerance: 1e-8, relativeTolerance: 1e-5 };
let index = 0, retries = 0, iterations = 0;
for (const hz of [32, 64]) {
    const dt = 1 / hz;
    const worst = [0, 0, 0, 0];
    for (const amplitude of [0, 0.025]) {
        const redundantGuide = amplitude !== 0;
        for (const joint of ["lock", "mate"]) {
            const model = await createSliderAssembly(source, { joint, amplitude, angularFrequency: 6, redundantGuide });
            assert.equal(model.removedConstraints, +redundantGuide);
            let control = tolerances;
            for (let frame = 1; frame <= hz; frame++) {
                const stiffness = frame > 6 * hz / 32 && frame <= 12 * hz / 32 ? 8000 : 10;
                if (frame === 6 * hz / 32 + 1) {
                    const before = model.state();
                    const maxAttempts = 1 + records[index][9];
                    assert.throws(() => model.stepControlled(dt, { ...control, stiffness, maxAttempts }), RangeError);
                    assert.deepEqual(model.state(), before);
                }
                control = model.stepControlled(dt, { ...control, stiffness });
                const { accepted, rejected, substeps } = control;
                assert.equal(accepted, substeps.length);
                assert.deepEqual(model.state(), substeps.at(-1));
                assert.equal(model.state().time, frame * dt);
                retries += rejected;
                iterations += control.iterations;
                for (const state of substeps) {
                    const row = records[index++];
                    assert.equal(row.length, 58);
                    assert.deepEqual(row.slice(0, 12), [+(joint === "mate"), hz, amplitude, model.removedConstraints,
                        frame, stiffness, control.stepSize, control.successfulSteps,
                        accepted, rejected, control.iterations, state.time]);
                    const values = [state.position, state.velocity, state.acceleration, state.multipliers];
                    assert.deepEqual(values.map(x => x.length), [12, 12, 12, 10]);
                    for (const [g, group] of values.entries()) {
                        for (const [j, x] of group.entries()) {
                            const y = row[12 + g * 12 + j];
                            const error = Math.abs(x - y);
                            worst[g] = Math.max(worst[g], error);
                            const limit = g < 2 ? 2e-12 : 2e-9;
                            assert.ok(error < limit, `row ${index} group ${g} field ${j}, ${x} vs ${y}`);
                        }
                    }
                }
            }
        }
    }
    if (process.env.CHRONO_HHT_REPORT) console.log(hz, worst);
}
assert.deepEqual([index, retries, iterations], [856, 20, 3509]);

const params = { cartMass: 1.5, pendulumMass: 0.75, inertia: 2, arm: 0.625, cartX: 0.25, angle: -0.8,
    amplitude: -0.05, angularFrequency: 3 };
const base = await createSliderAssembly(source, params);
const duplicate = await createSliderAssembly(source, { ...params, redundantGuide: true });
const options = { ...tolerances, stiffness: 75 };
assert.deepEqual(base.stepControlled(1 / 64, options), duplicate.stepControlled(1 / 64, options));
const before = base.state();
for (const edit of [{ maxIterations: 257 }, { minStep: 0 }, { relativeTolerance: -1 },
    { stateTolerance: NaN }, { multiplierTolerance: 0 }, { maxAttempts: 1.5 }, { stiffness: -1 }])
    assert.throws(() => base.stepControlled(1 / 64, edit), RangeError);
assert.deepEqual(base.state(), before);
assert.deepEqual(base.stepControlled(1 / 64, tolerances), duplicate.stepControlled(1 / 64, options));

for (const invalid of [{ joint: "bad" }, { redundantGuide: 1 }, { amplitude: NaN }, { angularFrequency: -1 },
    { cartMass: 0 }, { arm: -1 }, { alpha: 0.5 }, { unknown: true }])
    await assert.rejects(createSliderAssembly(source, invalid), RangeError);
const overflow = await createSliderAssembly(source, { amplitude: Number.MAX_VALUE, angularFrequency: 4 });
const initial = overflow.state();
assert.throws(() => overflow.stepControlled(1), RangeError);
assert.deepEqual(overflow.state(), initial);
