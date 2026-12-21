// src/tests/rust/multicore-resistance.sh drives real ChSystemMulticoreNSC.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSliding } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-resistance.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 132);
const dt = 1 / 256;
const zero = [0, 0, 0];
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const add = (a, b, k) => a.map((v, i) => v + k * b[i]);
const options = scene => ({
    spheres: Array.from({ length: scene === 1 ? 2 : 1 }, (_, i) => ({
        radius: .5, mass: i ? 1.5 : 1,
        position: [scene === 1 ? (i ? .5 : -.5) : -.375, .125, .5],
        velocity: scene === 2 ? zero : [i ? -.125 : .125, -.25, -.125],
        angularVelocity: scene === 2 ? [0, 0, .75] : [.5, 1, i ? -1 : .75],
    })),
    boxes: [{
        center: [0, 0, -.125], half: [2, 2, .125],
        velocity: scene === 2 ? zero : [.0625, .03125, .125],
        angularVelocity: [[0, .75, 0], [0, 0, .75], zero][scene],
    }],
    gravity: [0, 0, -10], friction: .45, normalIterations: 4, iterations: 8,
    resistance: { rolling: 1 / 32, spinning: scene === 2 ? 0 : 1 / 64, iterations: 12 },
});
let index = 0;
for (let id = 0; id < 3; ++id) {
    const config = options(id);
    // Matches the native replay bounds. Tilted local Jacobians can select
    // different APGD iterates near the solver's speed tolerance.
    const bounds = { geometry: 1e-9, impulse: 2e-7, couple: 1e-8, force: 5e-5,
        torque: 2e-5, position: 2e-8, velocity: 2e-7, spin: 1e-6 };
    const sim = await createMulticoreSliding(wasm, config);
    const split = await createMulticoreSliding(wasm, { ...config, partitions: 8 });
    for (let step = 1; step <= (id === 2 ? 4 : 64); ++step) {
        const row = rows[index++];
        const before = sim.state();
        const state = sim.step(dt);
        assert.deepEqual(state, split.step(dt));
        const { boxes, spheres, contacts, spinningIterations } = state;
        assert.ok(Number.isFinite(state.residual) && spinningIterations > 0 && spinningIterations <= 12);
        assert.equal(row.length, 27 + 12 * contacts.length);
        assert.deepEqual(row.slice(0, 3), [id, step, contacts.length]);
        const half = step * dt * .75 / 2;
        const expected = id === 2 ? [1, 0, 0, 0] : [Math.cos(half), 0, 0, 0];
        if (id !== 2) expected[2 + id] = Math.sin(half);
        boxes[0].orientation.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-14));
        let force = zero, torque = zero;
        const compare = (values, offset, key) => values.forEach((x, i) => {
            const error = Math.abs(x - row[offset + i]);
            assert.ok(error < (id === 0 ? bounds[key] : 1e-9),
                `scene ${id} step ${step} ${key} component ${i} error ${error}`);
        });
        for (const [i, c] of contacts.entries()) {
            const { sphere, partner, normal, gap, impulse, angularImpulse } = c;
            const offset = 27 + 12 * i;
            assert.deepEqual([sphere, partner.sphere ?? -1], row.slice(offset, offset + 2));
            compare([gap, ...normal], offset + 2, "geometry");
            compare(impulse, offset + 6, "impulse");
            compare(angularImpulse, offset + 9, "couple");
            if (id === 2 && step === 1) assert.ok(Math.abs(angularImpulse[2] + .075) < 1e-6);
            if (partner.box === undefined) continue;
            const point = add(before.spheres[sphere].position, normal, -(.5 + gap));
            const arm = add(point, before.boxes[0].center, -1);
            force = add(force, impulse, -1 / dt);
            torque = add(torque, add(cross(arm, impulse), angularImpulse, 1), -1 / dt);
        }
        compare(force, 3, "force");
        compare(torque, 6, "torque");
        for (const [i, b] of spheres.entries()) {
            compare(b.position, 9 + 9 * i, "position");
            compare(b.velocity, 12 + 9 * i, "velocity");
            compare(b.angularVelocity, 15 + 9 * i, "spin");
        }
    }
}
assert.equal(rows.length, index);

// The wall spins about its normal, preserving the incoming geometry.
// Relative velocity at the witness drives sliding without direct couples.
const plain = options(2);
delete plain.resistance;
plain.spheres[0].angularVelocity = zero;
plain.boxes[0].angularVelocity = [0, 0, 1];
const sliding = await createMulticoreSliding(wasm, plain);
const trial = sliding.step(dt);
assert.equal(trial.spinningIterations, 0);
assert.deepEqual(trial.contacts[0].angularImpulse, zero);
assert.ok(trial.contacts[0].impulse[0] < 0 && trial.contacts[0].impulse[1] < 0);

const original = options(1);
const failed = await createMulticoreSliding(wasm, original);
const before = failed.state();
assert.throws(() => failed.step(Number.MAX_VALUE), RangeError);
assert.deepEqual(failed.state(), before);
for (const bad of [
    { resistance: null },
    { resistance: { rolling: .01 } },
    { resistance: { rolling: -.1, spinning: 0 } },
    { resistance: { rolling: 0, spinning: Number.MAX_VALUE } },
    { resistance: { rolling: 0, spinning: 0, iterations: 0 } },
    { boxes: [{ ...original.boxes[0], angularVelocity: [NaN, 1, 0] }] },
]) await assert.rejects(createMulticoreSliding(wasm, { ...original, ...bad }), RangeError);
