// Compare the registration permutations from src/tests/rust/mesh-group.sh.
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
const h = 1/2048;
function scene(mode, order, radii = [1/16,1/16,1/16]) {
    world.reset([0,0,0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 1, recovery: 1, maxRecoverySpeed: 0 });
    const floor = z => [[-2,-2,z],[2,-2,z],[0,2,z]];
    const tip = [[0,0,-.125],[-.25,.25,0],[.25,.25,0]];
    const moving = mode === 0 || mode === 3;
    for (const role of order) {
        let points, z = 0, speed = 0;
        if (role === 0) {
            z = -.75;
            points = [floor(0)];
            if (!moving) speed = 8;
        } else if (role === 1) {
            if (moving) speed = -8;
            const top = mode === 1 ? floor(.125) : [[0,0,.125],[-.25,-.25,0],[.25,-.25,0]];
            points = [tip, top];
        } else if (mode === 1) {
            z = .875;
            points = [tip];
        } else if (mode === 3) {
            z = -.5;
            points = [floor(0)];
        } else {
            z = .75;
            points = [[[2,-2,0],[-2,-2,0],[0,2,0]]];
            if (mode === 2) speed = -8;
        }
        const triangles = points.map((_,i) => [3*i,3*i+1,3*i+2]);
        const id = addSharp(world, { mass: 2, inertia: [2,2,2], fixed: moving && role !== 1,
            position: [0,0,z], mesh: { vertices: points.flat(), triangles, sweepRadius: radii[role] } });
        if (speed) world.setVelocity(id, [0,0,speed]);
        if (mode === 3 && role === 1) world.setCollisionFilter(id, 0, 0xfffd);
        if (mode === 3 && role === 2) world.setCollisionFilter(id, 1, 0xffff);
    }
}

const rows = (await readFile(new URL("mesh-group.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 24);
let peak = 0;
for (const [mode, a, b, c, dt, steps, count, ...expected] of rows) {
    const order = [a,b,c];
    scene(mode, order);
    const before = order.map((_, id) => world.state(id));
    const result = world.stepMeshGroup(dt,h,641);
    assert.equal(world.time, dt);
    assert.equal(result.steps, steps);
    assert.equal(count, [3,2,2,1][mode]);
    assert.equal(result.impulses.length, count);
    assert.equal(result.first.upper, 1/16);
    assert.deepEqual(result.first.bodies, result.impulses[0].bodies);
    assert.deepEqual(world.contactReports(), []);
    const actual = [], momentum = [0,0,0];
    for (let id = 0; id < 3; ++id) {
        const { position, orientation, velocity, angularVelocity } = world.state(id);
        actual.push(...position, ...orientation, ...velocity, ...angularVelocity);
        momentum[id] = 2*(velocity[2]-before[id].velocity[2]);
    }
    for (const { bodies: [i,j], time, impulse } of result.impulses) {
        actual.push(i, j, time, ...impulse);
        momentum[i] += impulse[2];
        momentum[j] -= impulse[2];
    }
    if (mode === 1 || mode === 2) assert.ok(Math.hypot(...momentum) < 1e-10);
    assert.equal(actual.length, expected.length);
    actual.forEach((x,i) => { peak = Math.max(peak, Math.abs(x-expected[i])); });
}
assert.ok(peak < 1e-10);

scene(0,[0,1,2]);
const saved = world.checkpoint();
// The second bounce occurs before substep 500. A failed call keeps neither impulse.
assert.throws(() => world.stepMeshGroup(.375,h,500), { code: "MESH_STEP_BUDGET" });
assert.deepEqual(world.checkpoint(), saved);
assert.throws(() => world.stepMeshPair(.375,h,641), { code: "MESH_STEP_UNSUPPORTED" });
const result = world.stepMeshGroup(.375,h,641);
assert.deepEqual(result.impulses.map(s => s.bodies), [[0,1],[1,2],[0,1]]);
world.restore(saved);
assert.deepEqual(world.stepMeshGroup(.375,h,641), result);
world.restore(saved);
assert.deepEqual(world.stepMeshGroup(.01,h,1), { first: null, steps: 1, impulses: [] });
// A-B transfer would move initially stationary B too far relative to C.
// The displacement guard sees this before committing the trial state.
scene(1, [0,1,2], [127/1024,1/1024,1/1024]);
const initial = world.checkpoint();
assert.throws(() => world.stepMeshGroup(5/64,h,128), { code: "MESH_STEP_TRAVEL" });
assert.deepEqual(world.checkpoint(), initial);
const retry = world.stepMeshGroup(5/64,1/65536,1025);
assert.deepEqual(retry.impulses.map(s => s.bodies), [[0,1]]);
assert.ok(Math.abs(retry.impulses[0].impulse[2]-16) < 1e-9);
console.log({ cases: rows.length, peak });
