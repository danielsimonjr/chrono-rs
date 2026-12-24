// Physical SCARA marker poses, forward kinematics and dV/dq from robot-gravity.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createScara, createScaraModel } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const csv = await readFile(new URL("robot-gravity.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const lengths = [0.5, 0.375, 0.25, 0.125, 0.0625];
const masses = [2.5, 1.75, 2.25, 0.5, 0.625];
const models = await Promise.all([
    createScaraModel(module, { lengths }),
    createScaraModel(module, {
        lengths: new Float64Array(lengths), masses,
        base: { position: [0.25, -0.125, 0.5], rotation: [2, 1, -2, 4] },
    }),
    createScaraModel(module, {
        lengths: [0.25, 0.625, 0.375, 0.1875, 0.125], masses,
        base: { position: [-0.25, 0.5, -0.125], rotation: [1, 1, 0, 0] },
    }),
]);
const gravity = [undefined, [1, -8, -2.5], [-4, 1.5, -8]];
function close(actual, expected, tolerance = 1e-13) {
    assert.equal(actual.length, expected.length);
    actual.forEach((value, i) => assert.ok(Math.abs(value - expected[i]) < tolerance, `${value} vs ${expected[i]}`));
}
const pose = f => [...f.position, ...f.rotation];
assert.equal(rows.length, models.length * 13);
for (const [id, model] of models.entries()) {
    const kinematics = await createScara(module, { frames: model.frames, lengths: model.lengths });
    for (let step = 0; step < 13; ++step) {
        const row = rows[id * 13 + step];
        assert.equal(row.length, 97);
        assert.deepEqual(row.slice(0, 2), [id, step]);
        const q = row.slice(2, 6);
        const state = model.sample(q, gravity[id]);
        assert.equal(model.mass, row[6]);
        assert.deepEqual(model.masses, row.slice(7, 12));
        close(state.bodies.flatMap(pose), row.slice(12, 47));
        close(state.markers.flatMap(pose), row.slice(47, 82));
        close(pose(state.tool), row.slice(82, 89));
        close(pose(kinematics.forward(q)), row.slice(82, 89));
        close(state.centerOfMass, row.slice(89, 92));
        close([state.potential], row.slice(92, 93), 5e-13);
        close(state.compensation, row.slice(93), 5e-11);
    }
}
for (const invalid of [
    null, {}, { lengths, wrong: true }, { lengths: [1, 2] }, { lengths: [0, 1, 0, 1, 0] },
    { lengths: [1, 1, 1, -1, 1] }, { lengths: [NaN, 1, 1, 1, 1] },
    { lengths, base: { position: [0, 0, 0], rotation: [0, 0, 0, 0] } },
    { lengths, masses: [1, 1, 1, 1, 0] }, { lengths, masses: [1, 1, 1, 1, Infinity] },
    { lengths, masses: Array(5).fill(Number.MAX_VALUE) },
]) await assert.rejects(createScaraModel(module, invalid), RangeError);

const model = models[0], q = [0, 0, 0, 0];
for (const args of [[[]], [[1, 2, 3, Infinity]], [q, [0, NaN, 0]], [q, [0, Number.MAX_VALUE, 0]]]) {
    assert.throws(() => model.sample(...args), RangeError);
}
model.frames[4].position.fill(0);
model.masses.fill(0);
model.lengths.fill(0);
const home = model.sample(new Float64Array(q));
close(home.compensation, [0, 0, 0, 19.62]);
close(home.tool.position, [0.6875, 0.375, 0]);
