// Deterministic ChParticleEmitter cases with a moving ChFrameMoving owner.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createEmitter } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("moving-emitter.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 80);

const config = {
    gravity: [0, 0, 0], position: [0.25, -0.125, 0.0625],
    velocity: [0.125, -0.25, -2], angularVelocity: [0.25, 0.375, -0.125],
    chronoFlow: true, rate: 8, countLimit: 6, massLimit: 5,
    trigger: { shape: "rectangle", size: [4, 4] },
    families: [{ shape: "box", size: [1/32, 1/32, 1/32], density: 16384 }],
};

for (let id = 0; id < 4; ++id) {
    const emitter = await createEmitter(module, id % 2 ? {
        ...config, rateMode: "mass", rate: 6, countLimit: 8, massLimit: 2.625,
    } : config);
    for (let step = 1; step <= 20; ++step) {
        const row = rows[id * 20 + step - 1];
        assert.deepEqual(row.slice(0, 2), [id, step]);
        const result = emitter.step(1/16, {
            position: row.slice(2, 5), rotation: row.slice(5, 9),
            velocity: row.slice(9, 12), angularVelocity: row.slice(12, 15),
            ...(id < 2 ? {} : { inheritSpeed: false }),
        });
        assert.equal(result.time, step/16);
        assert.deepEqual([result.totalCount, result.totalMass, result.eventCount], row.slice(15, 18));
        assert.equal(result.eventMass, result.eventCount * 0.5);
        assert.equal(result.particles.length, result.totalCount);
        assert.equal(row.length, 18 + 13 * result.totalCount);
        for (const [i, body] of result.particles.entries()) {
            assert.equal(body.mass, 0.5);
            const actual = [...body.position, ...body.velocity, ...body.orientation, ...body.angularVelocity];
            actual.forEach((value, k) => {
                const expected = row[18 + 13 * i + k];
                assert.ok(Math.abs(value - expected) < 1e-12,
                    `case ${id} step ${step} body ${i} field ${k}: ${value} vs ${expected}`);
            });
        }
    }
}

await assert.rejects(createEmitter(module, { chronoFlow: 1 }), RangeError);
const seeded = {
    ...config, source: { shape: "disk", radius: 0.125 },
    uniformRotation: true, jitter: true, seed: 123, countLimit: 2,
};
const actual = await createEmitter(module, seeded);
const control = await createEmitter(module, seeded);
const moving = { position: [1, 2, 3], rotation: new Float64Array([2, 0, 0, 0]), velocity: [2, 3, 4] };
assert.deepEqual(actual.step(1/16, moving), control.step(1/16, moving));
for (const bad of [
    null, [], { rotation: [0, 0, 0, 0] }, { position: [1, 2] }, { velocity: [Infinity, 1, 0] },
    { angularVelocity: [NaN, 0, 1] }, { inheritSpeed: 0 }, { unexpected: true },
    // Reaches Rust and consumes trial random draws before angular integration fails.
    { angularVelocity: [0, 0, Number.MAX_VALUE] },
]) {
    assert.throws(() => actual.step(2, bad), RangeError);
}
assert.deepEqual(actual.step(1/16), control.step(1/16));
assert.deepEqual(actual.step(1/16, moving), control.step(1/16, moving));

// The pre-transform is per call. No motion leaks to the next stationary step.
const plain = await createEmitter(module, { ...config, chronoFlow: false });
assert.equal(plain.step(1/16, moving).totalCount, 0);
const [p] = plain.step(1/16).particles;
assert.deepEqual(p.velocity, config.velocity);
assert.deepEqual(p.position, config.position.map((x, i) => x + config.velocity[i]/16));
