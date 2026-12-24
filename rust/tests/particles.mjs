// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid, createCoupledSystem, createFlexibleSystem, createDem, resumeDem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const fluid = { h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 0 };
const stabilization = { deltaSph: 0.25, xsph: 0.5 };
const seed = sim => {
    sim.addParticle([0, 0, 0], [0, 1, 0], 4);
    sim.addParticle([1, 0, 0], [0, -1, 0], 2);
};

// Tangential relative motion gives zero continuity term. At one smoothing
// length, W = 1/(4 pi) and the radial derivative is -3/(4 pi).
const dt = 0.01;
const plain = await createFluid(module, fluid);
seed(plain);
plain.step(dt, "euler");
for (const [deltaSph, xsph] of [[0, 0], [1, 0], [0, 1], [0.25, 0.5]]) {
    const sim = await createFluid(module, { ...fluid, deltaSph, xsph });
    seed(sim);
    sim.step(dt, "euler");
    const shifted = xsph * 2 * 2 / (3 * 4 * Math.PI);
    const diffused = dt * 2 * deltaSph * 3 * 2 * (4 - 2) * (-0.75 / Math.PI) / 1.01;
    near(sim.particle(0).density, 4 + diffused / 2);
    near(sim.particle(1).density, 2 - diffused / 4);
    near(sim.particle(0).position[1], dt * (1 - shifted));
    near(sim.particle(1).position[1], -dt * (1 - shifted));
    for (const i of [0, 1]) {
        const p = sim.particle(i);
        assert.deepEqual(p.velocity, plain.particle(i).velocity);
        near(p.pressure, 9 * (p.density - fluid.restDensity));
    }
}

// The same stationary boundary marker on a rigid body and a shell triangle
// should produce identical midpoint fluid states and reaction forces.
const rigid = await createCoupledSystem(module, { ...fluid, ...stabilization });
const reference = await createCoupledSystem(module, fluid);
for (const sim of [rigid, reference]) {
    const wall = sim.addBody({ fixed: true, position: [-1, 0, 0] });
    sim.attachMarker(wall, [0, 0, 0]);
}
const flex = await createFlexibleSystem(module, { ...fluid, ...stabilization });
for (const p of [[-1, 0, 0], [-1, 1, 0], [-1, 0, 1]]) flex.addNode(p, true);
flex.addTriangle([0, 1, 2], { density: 60, thickness: 0.1, young: 1000, poisson: 0 });
flex.attachMarker(0, [1, 0, 0]);
for (const sim of [rigid, reference, flex]) {
    seed(sim);
    sim.step(dt);
}
assert.ok(rigid.particle(0).density < reference.particle(0).density);
assert.ok(rigid.particle(0).position[1] < reference.particle(0).position[1]);
assert.ok(rigid.fluidLoad(0).force[0] < 0);
for (const i of [0, 1]) assert.deepEqual(flex.particle(i), rigid.particle(i));
rigid.fluidLoad(0).force.forEach((f, i) => near(flex.markerForce(0)[i], f));
for (const create of [createFluid, createCoupledSystem, createFlexibleSystem]) {
    for (const key of ["deltaSph", "xsph"]) {
        for (const value of [-0.01, 1.01, null, "0.1", NaN, Infinity]) {
            await assert.rejects(create(module, { ...fluid, [key]: value }), RangeError);
        }
    }
}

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
