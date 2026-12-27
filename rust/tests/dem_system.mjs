// The ChSystemDem interface through Wasm on the scene of
// rust/tests/dem_system.rs: setters, grain queries and the checkpoint round
// trip, with closed-form values (tolerance 1e-12).
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-12, `${a} != ${b}`);
const scene = extra => createDem(module, { radius: 0.5, mass: 2, stiffness: 1e4, damping: 0, gravity: [0, 0, -9.81],
    min: [0, 0, 0], max: [10, 10, 10], ...extra,
    particles: [{ position: [2, 2, 5], velocity: [1, 0, 0] }, { position: [6, 6, 7], angularVelocity: [0, 3, 0] }] });

// createDem rejects a zero-grain system before any GPU-style reduction.
await assert.rejects(createDem(module, { radius: 0.5, mass: 2, stiffness: 1e4, damping: 0,
    min: [0, 0, 0], max: [10, 10, 10], particles: [] }), RangeError);
const sim = await scene({ integrator: "forwardEuler" });
sim.setParticleVelocity(0, [0, 0, 0]);
near(sim.maxParticleSpeed(), 0); // The second grain is spinning.
sim.setParticleVelocity(0, [12.5, 0, 0]);
sim.setParticleVelocity(1, [-3, 4, -12]);
near(sim.maxParticleSpeed(), 13);
sim.setParticleVelocity(1, [0, 0, 0]);
near(sim.maxParticleSpeed(), 12.5);
sim.setParticleVelocity(0, [1, 0, 0]);
assert.equal(sim.integrator, "forwardEuler");
assert.deepEqual([sim.radius, sim.mass, sim.particleCount], [0.5, 2, 2]);
assert.deepEqual(sim.gravity, [0, 0, -9.81]);
sim.setGravity([0, 0, -2]);
assert.throws(() => sim.setGravity([NaN, 0, 0]), RangeError);
assert.deepEqual(sim.gravity, [0, 0, -2]);
sim.setTime(3);
assert.throws(() => sim.setTime(-1), RangeError);
assert.equal(sim.time, 3);
sim.setParticlePosition(0, [3, 3, 5]);
sim.setParticleVelocity(0, [0, 2, 0]);
assert.throws(() => sim.setParticlePosition(2, [0, 0, 0]), RangeError);
assert.throws(() => sim.setParticleVelocity(0, [0, NaN, 0]), RangeError);
assert.deepEqual(sim.particle(0), { position: [3, 3, 5], velocity: [0, 2, 0] });
sim.setFixed(1, true);
assert.equal(sim.isFixed(1), true);
assert.throws(() => sim.setFixed(1, 1), RangeError);
sim.setAngularVelocity(0, [0, 0, 0]);
await sim.step(0.01);
near(sim.time, 3.01);
// After a step the clock cannot return to zero (a zero clock marks a fresh system).
assert.throws(() => sim.setTime(0), RangeError);
near(sim.time, 3.01);
const p = sim.particle(0);
near(p.velocity[2], -0.02);
near(p.position[1], 3.02);
assert.deepEqual(sim.particle(1).position, [6, 6, 7]);
assert.deepEqual(sim.angularVelocity(1), [0, 3, 0]);

const fresh = await scene({});
assert.deepEqual(fresh.particleRange(2), [5, 7]);
assert.equal(fresh.countAtOrAbove(2, 6), 1);
near(fresh.particlesKineticEnergy(), 0.5 * 2 + 0.5 * (0.4 * 2 * 0.25) * 9);
const back = await resumeDem(module, fresh.checkpoint());
await Promise.all([back.step(1e-3), fresh.step(1e-3)]);
assert.deepEqual(back.snapshot(), fresh.snapshot());
console.log("dem_system.mjs passed");
