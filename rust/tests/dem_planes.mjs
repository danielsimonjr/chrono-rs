// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const box = { radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10], particles: [{ position: [0.75, 0, 0.75] }] };
const floor = { position: [0, 0, 0], normal: [0, 0, 1] };
const dt = 0.01;
const empty = await createDem(module, box);
assert.equal(empty.planeCount, 0);
assert.throws(() => empty.plane(0), RangeError);
assert.deepEqual((await createDem(module, { ...box, planes: [] })).checkpoint(), empty.checkpoint());

// A lifting floor and a stationary side wall have independent reactions.
const sim = await createDem(module, { ...box, planes: [
    { ...floor, normal: new Float64Array([0, 0, 4]), velocity: [0, 0, 0.5] },
    { ...floor, normal: [2, 0, 0] },
] });
assert.equal(sim.planeCount, 2);
const initial = sim.plane(0);
assert.deepEqual(initial, { ...floor, velocity: [0, 0, 0.5], spin: 0, force: [0, 0, 0] });
assert.deepEqual(sim.plane(1).velocity, [0, 0, 0]);
await sim.step(dt);
// At 0.25 m overlap the Hertz scale is 0.5. Only the lifting floor adds
// 0.5 * 4 * 2 * 0.5 = 2 N from the relative normal velocity.
near(sim.plane(0).force[2], -27);
near(sim.plane(1).force[0], -25);
near(sim.plane(0).position[2], 0.005);
near(sim.particle(0).velocity[2], 27 * dt / box.mass);
near(sim.particle(0).velocity[0], 25 * dt / box.mass);
assert.deepEqual(sim.wallForces(), new Float64Array(18));
assert.deepEqual(initial.position, floor.position);
assert.deepEqual(initial.force, [0, 0, 0]);
const overlap = 1 - (sim.particle(0).position[2] - 0.005);
const speed = sim.particle(0).velocity[2] - 0.5;
await sim.step(dt);
near(sim.plane(0).force[2], -Math.sqrt(overlap) * (200 * overlap - 4 * 2 * speed));

// Spin about a translated axis gives 4 m/s tangential speed at x = 5 m.
// Check both directions and preserve tangential and angular history on resume.
for (const spin of [-2, 2]) {
    const turntable = { position: [3, -1, 0], normal: [0, 0, 3], velocity: [0.2, 0, 0], spin };
    const rotor = await createDem(module, { ...box, planes: [turntable], integrator: "chung",
        particles: [{ position: [5, -1, 0.75] }],
        friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" } });
    await rotor.step(dt);
    const state = rotor.plane(0);
    const shear = 0.5 * 200 * dt * (2 * spin);
    near(state.position[0], 3 + 0.2 * dt);
    near(state.force[0], -0.2);
    near(state.force[1], -shear);
    near(state.force[2], -25);
    near(rotor.particle(0).velocity[1], 1.5 * dt * shear / box.mass);
    near(rotor.angularVelocity(0)[0], 1.5 * dt * 0.75 * shear / 0.8);
    const saved = rotor.checkpoint();
    await assert.rejects(rotor.step(1e130, 2), RangeError);
    assert.deepEqual(rotor.checkpoint(), saved);
    assert.deepEqual(rotor.plane(0), state);
    await assert.rejects(resumeDem(module, saved.slice(0, -1)), RangeError);
    const replay = await resumeDem(module, saved);
    assert.equal(replay.planeCount, 1);
    assert.deepEqual(replay.plane(0), state);
    await replay.step(dt, 4);
    for (let i = 0; i < 4; ++i) await rotor.step(dt);
    assert.deepEqual(replay.plane(0), rotor.plane(0));
    assert.deepEqual(replay.checkpoint(), rotor.checkpoint());
}

// Even a fixed sphere can load both an oblique plane and a box face.
const support = await createDem(module, { ...box, particles: [{ position: [-9.25, 0.45, 0.6], fixed: true }],
    planes: [{ ...floor, normal: [0, 3, 4] }] });
await support.step(dt);
near(support.plane(0).force[1], -15);
near(support.plane(0).force[2], -20);
near(support.wallForces()[0], -25);

// The first translation is finite. Overflow on the second must roll back
// the entire batch, including the initially inactive plane.
const retreat = await createDem(module, { ...box, particles: [{ position: [0, 0, 2], fixed: true }],
    planes: [{ ...floor, velocity: [0, 0, -1e150] }] });
const before = retreat.checkpoint();
await assert.rejects(retreat.step(1e158, 2), RangeError);
assert.deepEqual(retreat.checkpoint(), before);
await retreat.step(1e158);
assert.ok(Number.isFinite(retreat.plane(0).position[2]) && retreat.plane(0).position[2] < -1e307);

for (const id of [-1, 0.5, 2, 2 ** 32, undefined]) assert.throws(() => sim.plane(id), RangeError);
const many = await createDem(module, { ...box, planes: Array(64).fill(floor) });
assert.equal(many.planeCount, 64);
assert.deepEqual(many.plane(63), many.plane(0));
for (const planes of [null, false, {}, [null], [[]], [{}], Array(65).fill(floor)]) {
    await assert.rejects(createDem(module, { ...box, planes }), RangeError);
}
for (const invalid of [{ position: null }, { position: [1, 2] }, { position: [NaN, 0, 0] },
    { normal: [0, 0, 0] }, { normal: [0, 1, Infinity] }, { normal: [1, 2, 3, 4] },
    { velocity: null }, { velocity: [1] }, { velocity: [0, 0, NaN] }, { spin: null },
    { spin: [0, 0, 1] }, { spin: "1" }, { spin: Infinity }]) {
    await assert.rejects(createDem(module, { ...box, planes: [floor, { ...floor, ...invalid }] }), RangeError);
}
