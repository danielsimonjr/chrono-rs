// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const dt = 0.01;

// Two spheres overlap each other and a third overlaps the bottom plane.
// Each particle weighs 20 N and each unmodified Hertz load is 25 N.
const dem = { radius: 1, mass: 2, stiffness: 200, gravity: [0, -6, -8],
    min: [-5, -5, 0], max: [5, 5, 8], particles: [
        { position: [-0.875, 0, 3] }, { position: [0.875, 0, 3] }, { position: [0, 0, 0.75] },
    ] };
const attraction = { cohesionRatio: 2, adhesionRatio: 1.5 };
const base = await createDem(module, dem);
for (const [cohesionRatio, adhesionRatio] of [[0, 0], [2, 0], [0, 1.5], [2, 1.5]]) {
    const sim = await createDem(module, { ...dem, cohesionRatio, adhesionRatio });
    if (!cohesionRatio && !adhesionRatio) assert.deepEqual(sim.checkpoint(), base.checkpoint());
    await sim.step(dt);
    const pair = 25 - 20 * cohesionRatio, wall = 25 - 20 * adhesionRatio;
    near(sim.particle(0).velocity[0], -pair * dt / dem.mass);
    near(sim.particle(1).velocity[0], pair * dt / dem.mass);
    near(sim.particle(2).velocity[2], (-8 + wall / dem.mass) * dt);
    near(sim.wallForces()[14], -wall);
}

// Tangential limits use the original normal load, even when attraction
// reverses the net normal force. Checkpoint both ratios with shear history.
const particles = dem.particles.map((p, i) => ({ ...p, velocity: [0, i === 1 ? -2 : 2, 0],
    angularVelocity: [0, i === 1 ? 0 : 1, 0] }));
for (const law of [
    { friction: { coefficient: 0.3, mode: "multi", stiffness: 1e5, damping: 2 } },
    { stiffness: undefined, material: { young: 2e4, poisson: 0.25, restitution: 0.8 },
        friction: { coefficient: 0.3 } },
]) {
    const options = { ...dem, ...law, particles, rollingResistance: { pair: 0.1, wall: 0.2 } };
    const free = await createDem(module, options);
    const sim = await createDem(module, { ...options, ...attraction });
    await Promise.all([free.step(0.001), sim.step(0.001)]);
    for (const i of [0, 1, 2]) {
        assert.deepEqual(sim.angularVelocity(i), free.angularVelocity(i));
        near(sim.particle(i).velocity[1], free.particle(i).velocity[1]);
    }
    near(sim.particle(0).velocity[0] - free.particle(0).velocity[0], 0.02);
    near(sim.wallForces()[14] - free.wallForces()[14], 30);
    const saved = sim.checkpoint();
    await assert.rejects(sim.step(1e155, 2), RangeError);
    assert.deepEqual(sim.checkpoint(), saved);
    const replay = await resumeDem(module, saved);
    await Promise.all([sim.step(0.001, 4), replay.step(0.001, 4)]);
    assert.deepEqual(replay.snapshot(), sim.snapshot());
    assert.deepEqual(replay.checkpoint(), sim.checkpoint());
}
for (const key of ["cohesionRatio", "adhesionRatio"]) {
    for (const value of [-0.01, null, false, "1", NaN, Infinity]) {
        await assert.rejects(createDem(module, { ...dem, [key]: value }), RangeError);
    }
}

// Grains within one diameter: each touches every other one. 13 grains step (12 partners each,
// MAX_SPHERES_TOUCHED_BY_SPHERE of ChDemDefines.h); 14 are refused unchanged, where the CUDA kernel aborts.
for (const [count, ok] of [[13, true], [14, false]]) {
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.ok(raw.dem_init(0.01, 0.001, 1e5, 0.1, 0, -9.81, 0, -1, -1, -1, 1, 1, 1));
    for (let i = 0; i < count; i++) assert.ok(raw.dem_add(i * 1e-7, 0, 0, 0, 0, 0));
    const energy = raw.dem_kinetic_energy();
    assert.equal(raw.dem_run(1e-6, 1) > 0, ok, `${count} grains`);
    assert.equal(raw.dem_time() > 0, ok);
    if (!ok) assert.equal(raw.dem_kinetic_energy(), energy);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20);
}
