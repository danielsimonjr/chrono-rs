// Replays the single vertical block of the 5 m sphere in SEA-Stack and Chrono_core.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createHeave } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("tdpf-heave.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const near = (a, b, tolerance) => assert.ok(Math.abs(a - b) <= tolerance, `${a} vs ${b}`);
const cases = [
    {},
    { amplitude: 0, damping: 0, position: -1 },
    { amplitude: 1.15, period: 7.3, phase: 0.37, rampDuration: 1.25, velocity: -0.12 },
];
let row = 0;
for (const [scene, options] of cases.entries()) {
    const body = await createHeave(source, options);
    const steps = scene === 2 ? 750 : 6667;
    const dt = scene === 2 ? 0.024 : 0.015;
    let mean = 0, cosine = 0, sine = 0;
    const initial = body.state();
    let state = initial;
    for (let i = 1; i <= steps; ++i) {
        const sample = body.step(dt);
        assert.deepEqual(sample.start, state);
        state = sample.end;
        if (scene === 0 && i > steps - 1000) {
            const theta = 2 * Math.PI / 5 * state.time;
            mean += state.position;
            cosine += state.position * Math.cos(theta);
            sine += state.position * Math.sin(theta);
        }
        if (i > 8 && i % 50 && i !== steps) continue;
        const reference = rows[row++];
        const harmonics = scene === 0 && i === steps;
        assert.equal(reference.length, harmonics ? 14 : 11);
        assert.deepEqual(reference.slice(0, 2), [scene, i]);
        assert.deepEqual(body.state(), state);
        near(state.time, reference[2], 1e-11);
        near(state.position, reference[3], 1e-11);
        near(state.velocity, reference[4], 1e-11);
        near(sample.elevation, reference[5], 1e-11);
        near(sample.hydrostatic, reference[6], 1e-6);
        near(sample.radiation, reference[7], 1e-6);
        near(sample.excitation, reference[8], 1e-6);
        near(sample.damping, reference[9], 1e-6);
        near(sample.acceleration, reference[10], 1e-11);
        if (harmonics) {
            const prediction = body.regularResponse(dt);
            near(prediction.mean, reference[11], 1e-10);
            near(prediction.amplitude, reference[12], 1e-10);
            near(prediction.lag, reference[13], 1e-10);
            near(mean / 1000, reference[11], 1e-11);
            near(Math.hypot(cosine, sine) / 500, reference[12], 1e-11);
            near(Math.atan2(sine, cosine), reference[13], 1e-11);
        }
    }
    assert.deepEqual(body.reset(), initial);
    assert.equal(body.step().radiation, 0);
}

assert.equal(rows.length, row);
const model = {
    referenceZ: 0, buoyancy: 0, stiffness: 0, addedMass: 1,
    excitation: [[1, 2, Math.PI - 0.1], [3, 2, -Math.PI + 0.1]],
    radiation: [[0, 4], [0.5, 2], [2, -1]],
};
const options = { model, mass: 1, gravity: 2, velocity: 1, damping: 0, amplitude: 0, position: 0 };
const simple = await createHeave(source, options);
const [re, im] = simple.excitationTransfer(2);
near(re, -2 * Math.cos(0.1), 1e-14);
near(im, 0, 1e-14);
assert.throws(() => simple.regularResponse(), RangeError);
const first = simple.step(1);
assert.equal(first.end.velocity, 2);
for (const dt of [-1, 0, NaN, Infinity, Number.MAX_VALUE]) {
    assert.throws(() => simple.step(dt), RangeError);
    assert.deepEqual(simple.state(), first.end);
}
// Interpolation at lag .5 gives speed 1.5, with kernel 2 and width 1.
assert.equal(simple.step(1).radiation, -5);
assert.equal(simple.step(0.25).radiation, -2.25);
simple.reset();
assert.deepEqual(simple.step(1), first);
for (const invalid of [{ mass: 0 }, { damping: -1 }, { period: 0 }, { phase: Infinity }, { rampDuration: -1 },
    { gravity: NaN }, { amplitude: -1 }, { height: 0 }, { model: null }]) {
    await assert.rejects(createHeave(source, invalid), RangeError);
}
for (const invalid of [{ addedMass: -1 }, { excitation: [] }, { excitation: [[2, 1, 0], [2, 2, 1]] },
    { radiation: [[0, 1]] }, { radiation: [[1, 2], [2, 1]] }, { radiation: [[0, 1], [0, 2]] },
    { excitation: [[1, 1]] }, { radiation: [[0, 1], [2, NaN]] }, { stiffness: undefined }]) {
    await assert.rejects(createHeave(source, { model: { ...model, ...invalid } }), RangeError);
}

// Exactly two samples per wave and a lag that needs 100,001 retained samples.
const bounded = await createHeave(source, { period: 0.33 });
assert.throws(() => bounded.regularResponse(0.165), RangeError);
assert.throws(() => bounded.regularResponse(15 / 99999.5), RangeError);
assert.ok(bounded.regularResponse(15 / 99999).amplitude > 0);
