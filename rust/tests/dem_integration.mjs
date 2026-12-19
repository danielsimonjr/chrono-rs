// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const particle = { position: [0, 0, 5], velocity: [1, 0, 2] };
const box = { radius: 1, mass: 2, stiffness: 200, gravity: [0, 0, -10],
    min: [-10, -10, 0], max: [10, 10, 10], particles: [particle] };
const legacy = await createDem(module, box);
assert.equal(legacy.integrator, "centeredDifference");
assert.equal(legacy.isFixed(0), false);
const explicit = await createDem(module, { ...box, integrator: "centeredDifference",
    particles: [{ ...particle, fixed: false }] });
assert.deepEqual(explicit.checkpoint(), legacy.checkpoint());

// ChDemSMC.cuh uses zero acceleration history for the first Chung step.
// Under constant gravity the second step uses the previous acceleration.
for (const [integrator, beta, gamma] of [
    ["centeredDifference", 1, 1], ["forwardEuler", 0, 1],
    ["extendedTaylor", 0.5, 1], ["chung", 28 / 27, 1.5],
]) {
    const sim = await createDem(module, { ...box, integrator });
    const dt = 0.1, g = -10;
    await sim.step(dt);
    const z = 5 + dt * (2 + dt * beta * g);
    const vz = 2 + dt * gamma * g;
    near(sim.particle(0).position[2], z);
    near(sim.particle(0).velocity[2], vz);
    const saved = sim.checkpoint();
    const replay = await resumeDem(module, saved);
    assert.equal(sim.integrator, integrator);
    assert.equal(replay.integrator, integrator);
    assert.equal(replay.isFixed(0), false);
    assert.deepEqual(replay.checkpoint(), saved);

    // The first oversized step is finite. The next wall reaction overflows.
    const before = sim.snapshot();
    await assert.rejects(sim.step(1e130, 2), RangeError);
    assert.deepEqual(sim.snapshot(), before);
    assert.deepEqual(sim.checkpoint(), saved);
    assert.equal(sim.time, dt);
    await sim.step(dt);
    const nextBeta = integrator === "chung" ? 0.5 : beta;
    near(sim.particle(0).position[2], z + dt * (vz + dt * nextBeta * g));
    near(sim.particle(0).velocity[2], vz + dt * g);
    await replay.step(dt);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}

// A stationary center with prescribed surface motion drives a free sphere.
// A separate fixed sphere overlaps the lower Z wall by 0.25 m.
const driver = { position: [-0.875, 0, 3], velocity: [0, 1, 0], angularVelocity: [0, 0, 2], fixed: true };
const free = { position: [0.875, 0, 3] };
const support = { position: [6, 0, 0.75], fixed: true };
const dt = 0.01;
for (const moving of [0, 1]) {
    const fixed = 1 - moving;
    const particles = moving ? [driver, free, support] : [free, driver, support];
    const sim = await createDem(module, { ...box, gravity: [0, 0, 0], particles, integrator: "chung",
        friction: { mode: "multi", coefficient: 1, stiffness: 400, damping: 0 } });
    assert.deepEqual([0, 1, 2].map(i => sim.isFixed(i)), [0, 1, 2].map(i => i !== moving));
    assert.equal(sim.snapshot().length, 18);
    const initial = { position: driver.position, velocity: driver.velocity };
    assert.deepEqual(sim.particle(fixed), initial);
    await sim.step(dt);
    // Hertz scale 0.5, normal force 25 N, tangential slip 1 + 2 * 0.875 m/s.
    const shear = 0.5 * 400 * dt * (1 + 2 * 0.875);
    near(sim.particle(moving).velocity[0], dt * 1.5 * 25 / box.mass);
    near(sim.particle(moving).velocity[1], dt * 1.5 * shear / box.mass);
    near(sim.angularVelocity(moving)[2], -dt * 1.5 * shear * 0.875 / 0.8);
    const forces = sim.wallForces();
    assert.ok(forces instanceof Float64Array && forces.length === 18);
    near(forces[14], -25);
    forces.fill(0);
    near(sim.wallForces()[14], -25);
    const checkpoint = sim.checkpoint();
    await assert.rejects(resumeDem(module, checkpoint.subarray(0, checkpoint.length - 1)), RangeError);
    const replay = await resumeDem(module, checkpoint);
    assert.equal(replay.integrator, "chung");
    assert.deepEqual(replay.wallForces(), sim.wallForces());
    assert.deepEqual(replay.checkpoint(), checkpoint);
    await sim.step(dt, 4);
    for (let i = 0; i < 4; i++) await replay.step(dt);
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    assert.deepEqual(replay.snapshot(), sim.snapshot());
    assert.deepEqual(replay.angularVelocity(moving), sim.angularVelocity(moving));
    assert.deepEqual(replay.angularVelocity(fixed), driver.angularVelocity);
    assert.deepEqual(replay.particle(fixed), initial);
    assert.deepEqual(replay.particle(2).position, support.position);
    assert.equal(replay.isFixed(fixed), true);
    assert.equal(replay.isFixed(moving), false);
    assert.equal(replay.isFixed(2), true);
}

for (const integrator of ["", "Chung", "euler", 0, null, false, {}]) {
    await assert.rejects(createDem(module, { ...box, integrator }), RangeError);
}
for (const fixed of [null, 0, 1, "true", {}, []]) {
    await assert.rejects(createDem(module, { ...box, particles: [{ ...particle, fixed }] }), RangeError);
}
for (const id of [-1, 0.5, 1, 2 ** 32, null]) assert.throws(() => legacy.isFixed(id), RangeError);

// Validate raw ABI codes before narrowing them to the native enum or boolean.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.dem_integrator(), -1);
assert.equal(wasm.dem_is_fixed(0), -1);
assert.equal(wasm.dem_init(1, 2, 200, 0, ...box.gravity, ...box.min, ...box.max), 1);
assert.equal(wasm.dem_add(...particle.position, ...particle.velocity), 1);
assert.equal(wasm.dem_set_integrator(3), 1);
assert.equal(wasm.dem_set_fixed(0, 1), 1);
for (const code of [-1, 4, 256]) assert.equal(wasm.dem_set_integrator(code), 0);
assert.equal(wasm.dem_set_fixed(0, 2), 0);
assert.equal(wasm.dem_set_fixed(1, 0), 0);
assert.equal(wasm.dem_is_fixed(1), -1);
assert.equal(wasm.dem_integrator(), 3);
assert.equal(wasm.dem_is_fixed(0), 1);
