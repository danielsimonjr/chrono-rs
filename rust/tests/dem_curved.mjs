// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const box = { radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10], particles: [{ position: [2.25, 0, 0] }] };
const cylinder = { center: [0, 0, 0], radius: 3 };
const cone = { tip: [1, 2, 1], slope: 0.75, hmin: -2, hmax: 5 };
const floor = { position: [0, 0, -8], normal: [0, 0, 1] };
const dt = 0.01;
const empty = await createDem(module, box);
assert.equal(empty.cylinderCount, 0);
assert.equal(empty.coneCount, 0);
assert.deepEqual((await createDem(module, { ...box, cylinders: [], cones: [] })).checkpoint(), empty.checkpoint());

// Both sides of a cylinder use the prescribed normal. The Hertz factor
// is 0.5 and a relative velocity of +1 m/s contributes -4 N along X.
for (const outward of [false, true]) for (const rho of [2.25, 3.75]) {
    const wall = { ...cylinder, center: [1, -2, 3], velocity: [-0.5, 0.5, -1], outward };
    const sim = await createDem(module, { ...box, cylinders: [wall],
        particles: [{ position: [1 + rho, -2, 4], velocity: [0.5, 0, 0] }] });
    const initial = sim.cylinder(0);
    await sim.step(dt);
    const state = sim.cylinder(0);
    assert.deepEqual(initial, { ...wall, spin: 0, force: [0, 0, 0] });
    const reaction = outward ? -21 : 29;
    near(state.force[0], reaction);
    near(sim.particle(0).velocity[0], 0.5 - dt * reaction / box.mass);
    assert.deepEqual(state.center, [1 - dt / 2, -2 + dt / 2, 3 - dt]);
    assert.deepEqual(sim.wallForces(), new Float64Array(18));
}

// Place the grain 0.75 m along the normal from a point on a 3:4 slope.
// Reversing the spring leaves damping unchanged. The cone is frictionless.
for (const outward of [false, true]) for (const sign of [-1, 1]) {
    const n = [-0.6 * sign, 0, 0.8];
    const wall = { ...cone, slope: sign * cone.slope, velocity: [0.5, 0.5, 0.8], outward };
    const particle = { position: [3 + 0.75 * n[0], 2, 1.6 + 1.5 * sign],
        velocity: [0.5 + 0.5 * n[0], 3, 1.2] };
    const sim = await createDem(module, { ...box, cones: [wall], particles: [particle],
        friction: { coefficient: 1, stiffness: 100, damping: 0 } });
    await sim.step(dt);
    const state = sim.cone(0);
    for (let i = 0; i < 3; ++i) {
        near(state.tip[i], wall.tip[i] + dt * wall.velocity[i]);
        near(state.force[i], n[i] * (outward ? 27 : -23));
        near(sim.particle(0).velocity[i], particle.velocity[i] - dt * state.force[i] / box.mass);
    }
    near(state.hmin, cone.hmin + 0.8 * dt);
    near(state.hmax, cone.hmax + 0.8 * dt);
    assert.deepEqual(sim.angularVelocity(0), [0, 0, 0]);
}

// Each open world-height limit excludes the center until the first translation.
for (const dz of [-1, 1]) {
    const wall = { tip: [0, 0, 4], slope: 1, hmin: dz < 0 ? 6 : 5, hmax: dz < 0 ? 7 : 6, velocity: [0, 0, dz] };
    const sim = await createDem(module, { ...box, stiffness: undefined, damping: undefined,
        material: { young: 300, poisson: 0, restitution: 1 },
        cones: [wall], particles: [{ position: [2, 0, 6], fixed: true }] });
    await sim.step(dt);
    assert.deepEqual(sim.cone(0).force, [0, 0, 0]);
    await sim.step(dt);
    near(Math.hypot(...sim.cone(0).force), 200 * (1 - dt / Math.SQRT2) ** 1.5);
}

// A 2 rad/s cylinder gives 6 m/s surface speed at the projected point.
// Preserve its shear history and all moving boundaries across a failed batch.
const rotor = await createDem(module, { ...box, integrator: "chung", planes: [floor],
    cylinders: [{ ...cylinder, spin: 2, velocity: [0.2, 0, 0] }],
    cones: [{ ...cone, tip: [0, 0, -0.75], velocity: [0.2, 0, 0] }],
    friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" } });
await rotor.step(dt);
near(rotor.cylinder(0).force[1], -6);
near(rotor.angularVelocity(0)[2], 1.5 * dt * 0.75 * 6 / 0.8);
near(rotor.cone(0).force[0], -0.6 * (25 + 4 * 0.12));
const saved = rotor.checkpoint();
const first = await resumeDem(module, saved);
await first.step(1e130);
await assert.rejects(rotor.step(1e130, 2), RangeError);
assert.deepEqual(rotor.checkpoint(), saved);
await assert.rejects(resumeDem(module, saved.slice(0, -1)), RangeError);
const replay = await resumeDem(module, saved);
assert.equal(replay.cylinderCount, 1);
assert.equal(replay.coneCount, 1);
assert.deepEqual(replay.cylinder(0), rotor.cylinder(0));
assert.deepEqual(replay.cone(0), rotor.cone(0));
await replay.step(dt, 4);
for (let i = 0; i < 4; ++i) await rotor.step(dt);
assert.deepEqual(replay.checkpoint(), rotor.checkpoint());

for (const id of [-1, 0.5, 1, 2 ** 32, undefined]) {
    assert.throws(() => rotor.cone(id), RangeError);
    assert.throws(() => rotor.cylinder(id), RangeError);
}
const mixed = { ...box, cylinders: [cylinder], cones: [cone] };
const full = await createDem(module, { ...mixed, planes: Array(62).fill(floor) });
assert.deepEqual(full.cylinder(0), { ...cylinder, velocity: [0, 0, 0], spin: 0, outward: false, force: [0, 0, 0] });
assert.deepEqual(full.cone(0), { ...cone, velocity: [0, 0, 0], outward: false, force: [0, 0, 0] });
await assert.rejects(createDem(module, { ...mixed, planes: Array(63).fill(floor) }), RangeError);
for (const values of [null, false, {}, [null], [[]], [{}]]) {
    await assert.rejects(createDem(module, { ...box, cylinders: values }), RangeError);
    await assert.rejects(createDem(module, { ...box, cones: values }), RangeError);
}
const badMotion = [{ velocity: null }, { velocity: [0, 1] }, { velocity: [Infinity, 0, 0] },
    { outward: 1 }, { outward: null }, { outward: "false" }];
for (const invalid of [...badMotion, { center: [1, 2] }, { center: [0, NaN, 1] }, { radius: 0 },
    { radius: -1 }, { radius: "3" }, { radius: Infinity }, { spin: null }, { spin: NaN }]) {
    await assert.rejects(createDem(module, { ...box, cylinders: [{ ...cylinder, ...invalid }] }), RangeError);
}
for (const invalid of [...badMotion, { tip: null }, { tip: [1, NaN, 0] }, { slope: 0 }, { slope: "1" },
    { slope: -Infinity }, { hmin: 5 }, { hmax: -3 }, { hmax: Infinity }, { hmin: undefined }]) {
    await assert.rejects(createDem(module, { ...box, cones: [{ ...cone, ...invalid }] }), RangeError);
}
