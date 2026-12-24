// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, resumeDem, demRestitutionBeta } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-11, x + " != " + y);
const zero = [0, 0, 0];
const box = { radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: zero,
    min: [-10, -10, -10], max: [10, 10, 10], particles: [{ position: [3.5, 0, 0], velocity: [0.5, 0, 0] }] };
const sphere = { center: zero, radius: 3, mass: 6 };
const dt = 0.01;
const empty = await createDem(module, box);
assert.equal(empty.sphereCount, 0);
assert.throws(() => empty.sphere(0), RangeError);
assert.deepEqual((await createDem(module, { ...box, spheres: [] })).checkpoint(), empty.checkpoint());

// A fixed sphere keeps its surface velocity. Reversing the spring leaves
// damping unchanged at 1 m/s relative normal speed and 0.5 m overlap.
for (const outward of [false, true]) for (const materials of [false, true]) {
    const wall = { ...sphere, fixed: true, outward, velocity: [-0.5, 0, 0], angularVelocity: [1, 2, 3] };
    const law = materials ? { stiffness: undefined, damping: undefined,
        material: { young: 300, poisson: 0, restitution: Math.exp(-Math.PI) } } : {};
    const sim = await createDem(module, { ...box, ...law, spheres: [wall] });
    await sim.step(dt);
    // For coefficients the scale is sqrt(2 * 0.5 / 4) and damping uses
    // the whole grain mass. The material law uses r = 1 and reduced mass 1.5.
    const sn = 300 * Math.sqrt(0.5);
    const spring = materials ? sn / 3 : 50;
    // beta = -1/sqrt(2) in double; the float lines of the C++ give demRestitutionBeta.
    const betaScale = -Math.SQRT2 * await demRestitutionBeta(module, Math.exp(-Math.PI), { boundary: true });
    const damping = materials ? Math.sqrt(2 * (5 / 6) * 1.5 * sn) * betaScale : 4;
    const load = (outward ? -spring : spring) - damping;
    const { force, torque, ...state } = sim.sphere(0);
    assert.deepEqual(state, wall);
    near(force[0], -load);
    near(sim.particle(0).velocity[0], 0.5 + dt * load / box.mass);
    assert.deepEqual(torque, zero);
    assert.deepEqual(sim.wallForces(), new Float64Array(18));
}

// Start the grain 3.5 m from the sphere's updated center. Their arms at
// the common point are -0.875 and +2.625 m. Both spins contribute to slip.
const moving = { ...sphere, velocity: [0.5, 0, 0], angularVelocity: [0, 0, 2] };
const velocity = 0.5 + dt * 10;
const rotor = await createDem(module, { ...box, gravity: [10, 0, 0], integrator: "chung",
    spheres: [moving], friction: { coefficient: 1, stiffness: 200, damping: 0, mode: "multi" },
    rollingResistance: { wall: 0.1 },
    particles: [{ position: [3.5 + dt * velocity, 0, 0], velocity: [velocity, 0, 0], angularVelocity: [0, 0, 1] }] });
const initial = rotor.sphere(0);
await rotor.step(dt);
assert.deepEqual(initial, { ...moving, outward: false, fixed: false, force: zero, torque: zero });
const first = rotor.sphere(0);
near(first.velocity[0], velocity);
near(first.center[0], dt * velocity);
assert.deepEqual(first.angularVelocity, moving.angularVelocity);
const shear = 0.5 * 200 * dt * (0.875 + 2 * 2.625);
const rolling = 0.1 * 50 * 0.875;
near(first.force[0], -50);
near(first.force[1], -shear);
near(first.torque[2], -2.625 * shear - rolling);
near(rotor.angularVelocity(0)[2], 1 + 1.5 * dt * (-0.875 * shear + rolling) / 0.8);

// A failed second step must undo the whole batch, including the forces
// and moments needed to advance the boundary at the next accepted step.
const saved = rotor.checkpoint();
const probe = await resumeDem(module, saved);
await probe.step(1e130);
await assert.rejects(rotor.step(1e130, 2), RangeError);
assert.deepEqual(rotor.checkpoint(), saved);
assert.deepEqual(rotor.sphere(0), first);
await assert.rejects(resumeDem(module, saved.slice(0, -1)), RangeError);
const replay = await resumeDem(module, saved);
assert.equal(replay.sphereCount, 1);
assert.deepEqual(replay.sphere(0), first);
await rotor.step(dt);
const second = rotor.sphere(0);
const inertia = 0.4 * sphere.mass * sphere.radius ** 2;
for (let i = 0; i < 3; ++i) {
    const v = first.velocity[i] + dt * ((i === 0 ? 10 : 0) + first.force[i] / sphere.mass);
    near(second.velocity[i], v);
    near(second.center[i], first.center[i] + dt * v);
    near(second.angularVelocity[i], first.angularVelocity[i] + dt * first.torque[i] / inertia);
}
await replay.step(dt, 4);
await rotor.step(dt, 3);
assert.deepEqual(replay.checkpoint(), rotor.checkpoint());

// A coincident grain has a deterministic +X normal and zero lever arms.
const centered = await createDem(module, { ...box, particles: [{ position: zero }],
    spheres: [sphere, { ...sphere, center: [0, 0, 7], fixed: true }] });
await centered.step(dt);
near(centered.sphere(0).force[0], -800 * Math.SQRT2);
assert.deepEqual(centered.sphere(0).torque, zero);
assert.deepEqual(centered.sphere(1).force, zero);
for (const id of [-1, 0.5, 2, 2 ** 32, undefined]) assert.throws(() => centered.sphere(id), RangeError);

const mixed = { ...box, planes: [{ position: zero, normal: [0, 0, 1] }],
    cylinders: [{ center: zero, radius: 4 }], cones: [{ tip: zero, slope: 1, hmin: 0, hmax: 1 }] };
const full = await createDem(module, { ...mixed, spheres: Array(61).fill(sphere) });
assert.equal(full.sphereCount, 61);
assert.deepEqual(full.sphere(60), { ...sphere, velocity: zero, angularVelocity: zero,
    outward: false, fixed: false, force: zero, torque: zero });
await assert.rejects(createDem(module, { ...mixed, spheres: Array(62).fill(sphere) }), RangeError);
for (const spheres of [null, false, {}, [null], [[]], [{}], Array(1)]) {
    await assert.rejects(createDem(module, { ...box, spheres }), RangeError);
}
for (const invalid of [{ center: null }, { center: [1, 2] }, { center: [NaN, 0, 0] },
    { radius: 0 }, { radius: -1 }, { radius: Infinity }, { radius: "1" }, { mass: undefined },
    { mass: 0 }, { mass: -1 }, { mass: Infinity }, { mass: "2" }, { outward: 0 }, { outward: null },
    { fixed: "true" }, { fixed: 1 }, { velocity: null }, { velocity: [1, NaN, 0] },
    { angularVelocity: 1 }, { angularVelocity: [0, 0] }, { angularVelocity: [0, 0, Infinity] }]) {
    await assert.rejects(createDem(module, { ...box, spheres: [sphere, { ...sphere, ...invalid }] }), RangeError);
}
