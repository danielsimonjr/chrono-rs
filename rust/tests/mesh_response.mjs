// Automatic first split vs ChSystemNSC using the analytical impact time.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = .125, h = 1/1024;
const mesh = vertices => ({ vertices, triangles: [[0,1,2]], sweepRadius: 1/16 });
function setup() {
    world.reset([0,0,0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: .5, recovery: 1, maxRecoverySpeed: 0 });
}
function scene(z, spin, reverse) {
    setup();
    for (const plate of [!reverse, !!reverse]) {
        const vertices = plate ? [[-2,-2,0],[2,-2,0],[0,2,0]]
            : [[spin ? .25 : 0,0,0],[-.25,.25,.25],[.25,.25,.25]];
        const id = addSharp(world, { mass: 2, inertia: [2,2,2], position: [0,0,plate ? 0 : z], mesh: mesh(vertices) });
        world.setVelocity(id, [0,0,plate ? 1 : -3]);
        if (!plate && spin) world.setAngularVelocity(id, [0,0,2]);
    }
}

const cases = (await readFile(new URL("mesh-response.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(cases.length, 28);
let peak = 0, loaded = 0;
for (const [z, spin, reverse, t, steps, loadedSteps, ...expected] of cases) {
    scene(z, spin, reverse);
    const result = world.stepMeshPair(dt, h, 128);
    assert.equal(world.time, dt);
    assert.equal(result.steps, steps);
    assert.equal(result.loadedSteps, loadedSteps);
    loaded += loadedSteps;
    if (t < 0) assert.equal(result.first, null);
    else {
        const { lower, upper, faces, witness } = result.first;
        assert.ok(lower <= t && upper >= t);
        assert.deepEqual(faces, [0,0]);
        assert.ok(Math.abs(witness.relativeVelocity[2] - (reverse ? 4 : -4)) < 1e-12);
    }
    const values = result.impulse.map(j => reverse ? -j : j);
    let energy = 0;
    const momentum = [0,0,0];
    for (const id of [reverse, 1-reverse]) {
        const { position, orientation, velocity, angularVelocity } = world.state(id);
        values.push(...position, ...orientation, ...velocity, ...angularVelocity);
        for (let k = 0; k < 3; ++k) {
            energy += velocity[k]**2 + angularVelocity[k]**2;
            momentum[k] += 2*velocity[k];
        }
    }
    assert.equal(values.length, expected.length);
    values.forEach((x,i) => { peak = Math.max(peak, Math.abs(x - expected[i])); });
    const loss = loadedSteps ? 6/(spin ? 1.0625 : 1) : 0;
    assert.ok(Math.abs(10 + spin*4 - loss - energy) < 1e-6);
    assert.ok(Math.hypot(momentum[0], momentum[1], momentum[2]+4) < 1e-11);
}
assert.equal(loaded, 20);
assert.ok(peak < 1e-10);

scene(.375, 1, 0);
const saved = world.checkpoint();
assert.throws(() => world.stepMeshPair(dt, h, 8), { code: "MESH_STEP_BUDGET" });
for (const args of [[0,h,1],[dt,NaN,1],[dt,h,1.5],[dt,h,4097],[dt,h,0]]) {
    assert.throws(() => world.stepMeshPair(...args), RangeError);
}
assert.deepEqual(world.checkpoint(), saved);
world.step(dt);
assert.equal(world.contactReports().length, 0);
assert.ok(world.state(1).position[2] < world.state(0).position[2]);
world.restore(saved);
const fast = world.stepMeshPair(dt, dt, 128);
assert.ok(fast.steps > 2 && fast.loadedSteps === 1);
assert.ok(world.state(1).position[2] > world.state(0).position[2]);
assert.equal(world.stepMeshPair(dt, h, 1).loadedSteps, 0);

scene(.625, 0, 0);
assert.equal(world.stepMeshPair(dt, h, 1).loadedSteps, 0);
assert.equal(world.stepMeshPair(2*h, h, 2).loadedSteps, 1);
const reports = world.contactReports();
assert.equal(reports.length, 1);
assert.throws(() => world.stepMeshPair(dt, h, 1), { code: "MESH_STEP_BUDGET" });
assert.deepEqual(world.contactReports(), reports);
assert.equal(world.stepMeshPair(dt, h, 128).loadedSteps, 0);

scene(.375, 0, 0);
world.setCollisionFilter(0, 0, 0);
assert.equal(world.stepMeshPair(dt, h, 1).first, null);
world.applyForce(0, [0,0,1]);
const pending = world.checkpoint();
assert.throws(() => world.stepMeshPair(dt, h, 128), { code: "MESH_STEP_UNSUPPORTED" });
assert.deepEqual(world.checkpoint(), pending);

// The displaced tip's x coordinate is 5/8 + cos(t) after speed limiting.
setup();
addSharp(world, { fixed: true, mesh: mesh([[0,-4,-4],[0,4,-4],[0,0,4]]) });
const blade = addSharp(world, { mass: 2, inertia: [2,2,2], position: [.625,0,0],
    mesh: mesh([[0,0,0],[-.5,0,.25],[-.5,0,-.25]]) });
world.setReferenceToCom(blade, { position: [1,0,0] });
world.setAngularVelocity(blade, [0,0,4]);
world.setSpeedLimits(blade, { angular: 1, linear: 2 });
const turn = world.stepMeshPair(2.2, .0001, 1200);
assert.equal(turn.loadedSteps, 1);
assert.ok(turn.first.lower <= Math.acos(-.5) && turn.first.upper >= Math.acos(-.5));
assert.ok(Math.abs(turn.impulse[0] - 1.5*Math.sqrt(.75)/.875) < .0003);
assert.ok(Math.abs(turn.impulse[0] - 2*world.state(blade).velocity[0]) < 1e-10);

// Decimal durations must not create a tiny extra step due to summation.
scene(.125, 0, 0);
assert.equal(world.stepMeshPair(.01, .0001, 100).steps, 100);

// The solver advances the pose before velocity clamping. A cap on the
// reported rate must not hide that large positional correction.
scene(.0625, 0, 0);
world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 2 });
for (const id of [0,1]) {
    world.setVelocity(id, [0,0,0]);
    world.setSpeedLimits(id, { linear: .01 });
}
const beforeRecovery = world.checkpoint();
assert.throws(() => world.stepMeshPair(dt, dt, 1), { code: "MESH_STEP_TRAVEL" });
assert.deepEqual(world.checkpoint(), beforeRecovery);

// Relative travel at 1024 m/s spans 64 contact widths.
scene(2.125, 0, 0);
world.setVelocity(0, [0,0,256]);
world.setVelocity(1, [0,0,-768]);
const rush = world.stepMeshPair(1/128, 1/128, 256);
assert.equal(rush.first.upper, 1/512);
assert.ok(rush.steps > 100);
assert.equal(rush.loadedSteps, 1);
assert.ok(Math.abs(rush.impulse[2]-1536) < 1e-7);
assert.ok(world.state(1).position[2] > world.state(0).position[2]);
console.log({ loaded, peak });
