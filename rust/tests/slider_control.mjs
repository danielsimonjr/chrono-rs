import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("slider-control.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 180);

const dt = 1 / 32;
let index = 0;
for (const alpha of [-0.2, -0.1]) {
    const model = await createSliderPendulum(source, { alpha });
    let control = { stateTolerance: 1e-8, multiplierTolerance: 1e-8, relativeTolerance: 1e-5 };
    for (let frame = 1; frame <= 32; frame++) {
        const stiffness = frame >= 7 && frame <= 12 ? 8000 : 10;
        if (frame === 7) {
            const before = model.state();
            // Three rejected trials and one accepted substep exceed this budget.
            assert.throws(() => model.stepControlled(dt, { ...control, stiffness, maxAttempts: 4 }), RangeError);
            assert.throws(() => model.stepControlled(dt, { ...control, stiffness, minStep: dt / 4 }), RangeError);
            assert.deepEqual(model.state(), before);
        }
        control = model.stepControlled(dt, { ...control, stiffness });
        assert.equal(control.substeps.length, control.accepted);
        assert.equal(model.state().time, frame * dt);
        assert.deepEqual(model.state(), control.substeps.at(-1));
        for (const step of control.substeps) {
            const expected = rows[index++];
            assert.equal(expected.length, 25);
            assert.deepEqual(expected.slice(0, 9), [alpha, frame, stiffness, control.stepSize,
                control.successfulSteps, control.accepted, control.rejected, control.iterations, step.time]);
            const values = [step.energy, step.drift, ...step.position, ...step.velocity,
                ...step.acceleration, ...step.multipliers];
            for (const [j, x] of values.entries()) {
                const error = Math.abs(x - expected[9 + j]);
                const limit = j < 10 ? 2e-12 : 2e-9;
                assert.ok(error < limit, `row ${index} field ${j}: ${x} vs ${expected[9 + j]}`);
            }
        }
    }
}
assert.equal(index, rows.length);

const model = await createSliderPendulum(source, { cartX: 0.25 });
const start = model.state();
for (const option of [
    { stateTolerance: NaN }, { multiplierTolerance: 0 }, { maxIterations: 0 }, { maxIterations: 257 },
    { stiffness: -1 }, { stiffness: "10" }, { stepSize: -1 }, { relativeTolerance: -1 },
    { maxAttempts: 257 }, { successfulSteps: 2 ** 32 }, { successfulSteps: 1.5 }, { minStep: Infinity },
]) {
    assert.throws(() => model.stepControlled(dt, option), RangeError);
}
for (const invalid of [NaN, 0, -dt, Number.MIN_VALUE]) {
    assert.throws(() => model.stepControlled(invalid), RangeError);
}
assert.deepEqual(model.state(), start);
