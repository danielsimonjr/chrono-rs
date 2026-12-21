import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphereDrop } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("coupling-buoyancy.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const near = (value, reference) => assert.ok(Math.abs(value - reference) < 1e-12, `${value} vs ${reference}`);

let row = 0;
for (const [id, settings] of [
    {}, { height: -0.2, velocity: 0.4, windows: 80, windowSize: 0.0025 },
].entries()) {
    const model = await createSphereDrop(wasm, settings);
    const width = settings.windowSize ?? 0.001;
    for (let i = 1; i <= (settings.windows ?? 1000); i++) {
        const start = model.state();
        const sample = model.sample(start.height, start.velocity);
        const next = model.trial();
        assert.deepEqual(next.start, start);
        assert.equal(next.force, sample.force);
        assert.equal(next.depth, sample.depth);
        if (i === 112 || i === 51) {
            model.reject();
            assert.notDeepEqual(model.trial(-20).end, next.end);
            model.reject();
            assert.deepEqual(model.state(), start);
            assert.deepEqual(model.trial(), next);
        }
        assert.deepEqual(model.accept(), next);
        const end = model.state();
        assert.deepEqual(next.end, end);
        assert.equal(end.window, i);
        near(next.fluidImpulse + next.solidImpulse, 0);
        const history = 0.3 * 3.522 * 0.001 * (start.acceleration - end.acceleration);
        near(3.522 * (end.velocity - start.velocity), -3.522 * 9.8 * width + next.solidImpulse + history);
        const actual = [
            id, i, next.substeps, start.time, end.time, start.height, start.velocity, start.acceleration,
            next.depth, next.force, next.solidImpulse, end.height, end.velocity, end.acceleration,
        ];
        const expected = rows[row++];
        assert.equal(actual.length, expected.length);
        actual.forEach((value, k) => near(value, expected[k]));
    }
    const done = model.state();
    assert.throws(() => model.step(), RangeError);
    assert.deepEqual(model.state(), done);
}
assert.equal(row, rows.length);

const sphere = await createSphereDrop(wasm, { density: 2, fluidGravity: 3, radius: 1, dragCoefficient: 1 });
assert.equal(sphere.sample(1, -5).force, 0);
near(sphere.sample(-2, 0).force, 8 * Math.PI);
near(sphere.sample(0, 1).force, 3 * Math.PI);
near(sphere.sample(0, -1).force, 5 * Math.PI);
assert.throws(() => sphere.sample(NaN, 0), RangeError);
assert.throws(() => sphere.accept(), RangeError);
assert.throws(() => sphere.reject(), RangeError);
assert.throws(() => sphere.trial(Infinity), RangeError);
const trial = sphere.trial();
assert.throws(() => sphere.step(), RangeError);
assert.throws(() => sphere.trial(0), RangeError);
sphere.reject();
assert.deepEqual(sphere.step(), trial);
for (const invalid of [
    { radius: 0 }, { mass: Infinity }, { fluidGravity: -1 }, { windows: 0 },
    { windowSize: 0.02 }, { solidStep: 1e-30 }, { dragCoefficient: -1 }, { window: 3 },
]) await assert.rejects(createSphereDrop(wasm, invalid), RangeError);
