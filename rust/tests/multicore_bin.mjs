// Replays src/tests/rust/multicore-bin.sh against the packaged Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSliding } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-bin.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 271);
const ball = position => ({ position, radius: .15, mass: 1 });
const dt = .001;
const origin = [0, 0, 0];
const belt = [.5, .125, .0625];
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const sum = (a, b, k) => a.map((x, i) => x + k * b[i]);
function scene(moving) {
    const angle = moving ? 0 : Math.PI / 20;
    const s = Math.sin(angle), c = Math.cos(angle);
    const wall = ([x, y, z], half) => ({
        center: [x * c + z * s, y, z * c - x * s], half,
        orientation: [Math.cos(angle / 2), 0, Math.sin(angle / 2), 0], velocity: moving ? belt : origin,
    });
    const boxes = [
        wall([0, 0, -.1], [2, 2, .1]),
        wall([-2.1, 0, .5], [.1, 2, .5]), wall([2.1, 0, .5], [.1, 2, .5]),
        wall([0, -2.1, .5], [2, .1, .5]), wall([0, 2.1, .5], [2, .1, .5]),
    ];
    const spheres = moving ? [
        { ...ball([0, 0, .15]), angularVelocity: [0, .5, 0] },
        { ...ball([0, 0, .45]), mass: 1.5 },
        { ...ball([1.85, 0, .15]), velocity: [.75, 0, 0] },
    ] : Array.from({ length: 25 }, (_, i) => ball([.4 * (Math.floor(i / 5) - 2), .4 * (i % 5 - 2), 1]));
    return { spheres, boxes };
}
let index = 0;
for (const id of [0, 1]) {
    // Best-iterate selection is sensitive to dot-product order. C++ uses
    // body-local spin and sparse matrices, with a 1e-6 m/s stop threshold.
    const bounds = id ? [1e-6, 1e-6, 1e-10, 1e-9, 1e-8] : [1e-3, 1e-3, 1e-9, 2e-7, 2e-7];
    const options = scene(id);
    const sim = await createMulticoreSliding(wasm, options);
    const split = await createMulticoreSliding(wasm, { ...options, partitions: 8 });
    for (let step = 1; step <= (id ? 128 : 512); ++step) {
        const before = sim.state();
        const state = sim.step(dt);
        assert.deepEqual(state, split.step(dt));
        const { spheres, contacts } = state;
        assert.ok(Number.isFinite(state.residual));
        assert.equal(state.iterations.every(x => x === 0), contacts.length === 0);
        if (id) {
            const floor = sum([0, 0, -.1], belt, step * dt);
            assert.ok(Math.hypot(...sum(state.boxes[0].center, floor, -1)) < 1e-14);
        }
        let force = origin, torque = origin;
        for (const { sphere, partner, normal, gap, impulse, normalImpulse } of contacts) {
            const slide = sum(impulse, normal, -normalImpulse);
            assert.ok(Math.hypot(...slide) <= Math.fround(.4) * normalImpulse + 1e-13);
            if (partner.box === undefined) continue;
            const point = sum(before.spheres[sphere].position, normal, -(.15 + gap));
            const arm = sum(point, belt, id ? -(step - 1) * dt : 0);
            force = sum(force, impulse, -1 / dt);
            torque = sum(torque, cross(arm, impulse), -1 / dt);
        }
        if (!id && step < 376 && step !== 1 && step % 64) continue;
        const row = rows[index++];
        assert.equal(row.length, 36);
        assert.deepEqual(row.slice(0, 3), [id, step, contacts.length]);
        const samples = [0, Math.floor(spheres.length / 2), spheres.length - 1]
            .flatMap(i => [...spheres[i].position, ...spheres[i].velocity, ...spheres[i].angularVelocity]);
        [...force, ...torque, ...samples].forEach((x, i) => {
            const error = Math.abs(x - row[i + 3]);
            const group = i < 6 ? Math.floor(i / 3) : 2 + Math.floor((i - 6) % 9 / 3);
            assert.ok(error < bounds[group], `scene ${id} step ${step} component ${i}, error ${error}`);
        });
    }
}
assert.equal(index, rows.length);

const pair = await createMulticoreSliding(wasm, {
    spheres: [ball(origin), { ...ball([0, .3, 0]), velocity: [.7, -1, 0] }],
    gravity: origin, normalIterations: 0, tolerance: 1e-7,
});
const hit = pair.step(dt);
assert.equal(hit.contacts.length, 1);
assert.equal(hit.iterations[0], 0);
assert.ok(hit.iterations[1] > 0 && hit.residual < 2e-8);
assert.deepEqual(hit.contacts[0].partner, { sphere: 0 });
assert.ok(Math.hypot(...sum(hit.contacts[0].impulse, [-.1, .5, 0], -1)) < 1e-8);

const options = scene(true);
const failed = await createMulticoreSliding(wasm, options);
const saved = failed.state();
for (const invalid of [0, -1, Number.MAX_VALUE, NaN]) {
    assert.throws(() => failed.step(invalid), RangeError);
    assert.deepEqual(failed.state(), saved);
}
for (const bad of [
    { friction: -1 }, { tolerance: NaN }, { partitions: 0 }, { iterations: 0 }, { normalIterations: 1025 },
    { boxes: [{ ...options.boxes[0], orientation: [0, 0, 0, 0] }] },
    { spheres: [{ ...options.spheres[0], angularVelocity: [1, 2, NaN] }] },
]) await assert.rejects(createMulticoreSliding(wasm, { ...options, ...bad }), RangeError);

// APGD backtracking on a single sphere with inverse mass 3.
const one = await createMulticoreSliding(wasm, {
    spheres: [{ position: [0, 0, .125], radius: .125, mass: 1/3, velocity: [0, 0, -2] }],
    boxes: [{ center: [0, 0, -.5], half: [1, 1, .5] }],
    gravity: origin, normalIterations: 0, iterations: 1, friction: 0,
});
const trial = one.step(dt);
assert.deepEqual(trial.iterations, [0, 1]);
assert.equal(trial.contacts[0].normalImpulse, .5);
assert.equal(trial.spheres[0].velocity[2], -.5);
assert.ok(Math.abs(trial.residual - .5) < 1e-14);
