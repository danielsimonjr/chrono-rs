// Set CHRONO_HHT_CHECKPOINT_DIR to export the records for C++ reload.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createSliderAssembly, createSliderPendulum, createSpringNetwork } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await fixture("hht-checkpoint.csv")).trim().split("\n").map(s => s.split(",").map(Number));
const options = { relativeTolerance: 1e-5, stateTolerance: 1e-8, multiplierTolerance: 1e-8 };
const slider = joint => createSliderAssembly(module, {
    joint, amplitude: 0.025, angularFrequency: 6, redundantGuide: true,
});
const numbers = text => text.trim().split(/\s+/).slice(1).map(Number);
assert.equal(rows.length, 96);
for (const restart of [0, 8, 13]) {
    for (const [kind, joint] of ["lock", "mate"].entries()) {
        const model = await slider(joint);
        const name = `hht-${kind}-${restart}.txt`;
        const text = await fixture("hht-checkpoint/" + name);
        let control = { ...options, ...model.loadCheckpoint(text) };
        const expected = [restart ? 1 / 256 : 1e6, restart === 13 ? 8 : 0];
        assert.deepEqual([...model.saveInternalState(control)], expected);
        const exported = model.saveCheckpoint(control);
        assert.deepEqual(numbers(exported), numbers(text));
        if (process.env.CHRONO_HHT_CHECKPOINT_DIR)
            await writeFile(join(process.env.CHRONO_HHT_CHECKPOINT_DIR, name), exported);
        for (let frame = restart + 1; frame <= restart + 4; ++frame) {
            const stiffness = frame >= 7 && frame <= 12 ? 8000 : 10;
            control = model.stepControlled(1 / 32, { ...control, stiffness });
            const { step, total } = model.counts();
            for (const s of control.substeps) {
                const r = rows.shift();
                assert.equal(r.length, 64);
                assert.deepEqual(r.slice(0, 13), [restart, kind, 32, 0.025, 1, frame, stiffness, control.stepSize,
                    control.successfulSteps, control.accepted, control.rejected, control.iterations, s.time]);
                assert.deepEqual(r.slice(59), [step.setupCalls, step.solveCalls, total.iterations,
                    total.setupCalls, total.solveCalls]);
                const fields = [...s.position, ...s.velocity, ...s.acceleration, ...s.multipliers];
                fields.forEach((x, i) => assert.ok(Math.abs(x - r[13 + i]) < (i < 24 ? 2e-12 : 2e-9),
                    `${joint} from ${restart} at ${s.time}, field ${i}: ${x} vs ${r[13 + i]}`));
            }
            const saved = model.saveCheckpoint(control);
            const restored = await slider(joint);
            const stored = restored.loadCheckpoint(saved);
            assert.deepEqual(restored.saveInternalState(stored), model.saveInternalState(control));
            assert.equal(restored.saveCheckpoint(stored), saved);
        }
    }
}
assert.equal(rows.length, 0);

// The two-entry block is shared by all three implicit controller interfaces.
const assembly = await slider("mate");
for (const model of [assembly, await createSliderPendulum(module),
    await createSpringNetwork(module, { masses: [1], springs: [] })]) {
    assert.deepEqual([...model.saveInternalState()], [1e6, 0]);
    const control = { stepSize: 0.125, successfulSteps: 2 ** 32 - 1 };
    assert.deepEqual(model.loadInternalState(model.saveInternalState(control)), control);
    for (const bad of [null, "10", [], [0, 0], [1, 2, 3], [1, 3.5], [NaN, 0], [-1, 0],
        [Infinity, 2], [1, -1], [1, 2 ** 32], [1, "2"], { length: 2 ** 40 }])
        assert.throws(() => model.loadInternalState(bad), RangeError);
    for (const bad of [null, [], { successfulSteps: 1 }, { stepSize: -1 }, { stepSize: NaN },
        { successfulSteps: 2 ** 32 }]) assert.throws(() => model.saveInternalState(bad), RangeError);
}

const good = await fixture("hht-checkpoint/hht-1-8.txt");
const control = assembly.stepControlled(0.01, options);
const saved = assembly.saveCheckpoint(control);
const counts = assembly.counts();
for (const invalid of [undefined, "", good.repeat(10), good.slice(0, -3), good + "0\n", "☃" + good,
    good.replace("14 12", "18446744073709551615 12"), good.replace("72 12 1", "99999999999 12 1"),
    good.replace("41 4 0 8", "41 4 0 4294967296"), good.replace("41 4 0 8", "41 4 1 8"),
    good.replace(" 10 1 ", " 10 2 "), good.replace(" 12 2 ", " 11 2 "), good.replace(" 12 2 ", " 12 0 "),
    good.replace("0.00390625", "NaN"), good.replace("0.00390625 0", "0.00390625 1.2"),
    good.replace("0.9982905622802366", "1.4"), good.replace("-0.46661966302351854", "0"),
    good.replace("0.00390625 0", "x00 0")]) {
    assert.notEqual(invalid, good);
    assert.throws(() => assembly.loadCheckpoint(invalid), RangeError);
    assert.equal(assembly.saveCheckpoint(control), saved);
    assert.deepEqual(assembly.counts(), counts);
}

// Generate new SYSTEM files from integration, independent of the reader.
for (const [kind, joint] of ["lock", "mate"].entries()) {
    const model = await slider(joint);
    let current = options;
    for (let frame = 0; frame <= 13; frame++) {
        if (frame) current = model.stepControlled(1 / 32,
            { ...current, stiffness: frame >= 7 && frame <= 12 ? 8000 : 10 });
        if (![0, 8, 13].includes(frame)) continue;
        const name = `hht-${kind}-${frame}.txt`;
        const expected = numbers(await fixture("hht-checkpoint/" + name));
        const text = model.saveCheckpoint(current);
        const actual = numbers(text);
        assert.equal(actual.length, 102);
        assert.equal(expected.length, 102);
        actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < (i < 29 ? 2e-12 : 2e-9)));
        assert.deepEqual(actual.slice(98), expected.slice(98));
        if (process.env.CHRONO_HHT_FRESH_DIR)
            await writeFile(join(process.env.CHRONO_HHT_FRESH_DIR, name), text);
    }
}
