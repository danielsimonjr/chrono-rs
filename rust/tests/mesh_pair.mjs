// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem, parseObj } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const dt = 0.001;
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, a + " != " + b);
function near3(actual, expected) {
    expected.forEach((x, i) => near(actual[i], x));
}

// The flat face points up. Just the low vertex of the inclined triangle
// lies inside the combined sweep radius. The bare triangles are disjoint.
const sheet = await parseObj(module, "v -1 -1 0\nv 1 -1 0\nv 0 1 0\nf 1 2 3");
const tip = {
    vertices: [[0, 0, 0], [-0.25, 0.25, 0.5], [0.25, 0.25, 0.5]],
    triangles: [[0, 1, 2]],
};
const gap = 3 / 32;
for (const [lower, upper] of [[0, 1 / 8], [1 / 8, 0], [1 / 32, 3 / 32]]) {
    for (const reverse of [false, true]) {
        const world = await createSystem(module);
        world.setSpringDamper();
        // This test checks the analytic contact path, not the Bullet default.
        world.setMeshContactMode("auto");
        const floor = { mass: 4, mesh: { ...sheet, sweepRadius: lower } };
        const probe = { mass: 2, position: [0.125, 0, gap], mesh: { ...tip, sweepRadius: upper } };
        const ids = (reverse ? [probe, floor] : [floor, probe]).map(body => world.addBody(body));
        const [a, b] = reverse ? ids.reverse() : ids;
        world.setCollisionFilter(a, 0, 0);
        assert.deepEqual(world.contacts(), []);
        world.setCollisionFilter(a, 0, 1);
        const hits = world.contacts();
        assert.equal(hits.length, 1);
        const [hit] = hits;
        assert.deepEqual([hit.a, hit.b].sort(), [0, 1]);
        near(hit.depth, -1 / 32);
        near(hit.effectiveRadius, 0.1);
        near3(hit.normal, [0, 0, hit.a === a ? 1 : -1]);
        near3(hit.a === a ? hit.pointA : hit.pointB, [0.125, 0, lower]);
        near3(hit.a === a ? hit.pointB : hit.pointA, [0.125, 0, gap - upper]);

        world.setVelocity(a, [0, 0, 0.5]);
        world.setVelocity(b, [0, 0, -0.5]);
        world.step(dt);
        // Displacement contributes 312.5 N, closing speed adds 10 N.
        const force = 322.5;
        near3(world.contactLoad(a).force, [0, 0, -force]);
        near3(world.contactLoad(b).force, [0, 0, force]);
        near3(world.contactLoad(a).torque, [0, force / 8, 0]);
        near3(world.contactLoad(b).torque, [0, 0, 0]);
        near(world.state(a).velocity[2], 0.5 - dt * force / 4);
        near(world.state(b).velocity[2], -0.5 + dt * force / 2);

        const replay = await createSystem(module);
        replay.setSpringDamper();
        replay.setMeshContactMode("auto");
        const saved = world.checkpoint();
        replay.restore(saved);
        assert.deepEqual(replay.checkpoint(), saved);
        assert.deepEqual(replay.contacts(), world.contacts());
        for (let i = 0; i < 5; ++i) {
            world.step(dt);
            replay.step(dt);
            assert.deepEqual(replay.contactLoad(b), world.contactLoad(b));
            assert.deepEqual(replay.checkpoint(), world.checkpoint());
        }
    }
}

// Rotate both meshes into the YZ plane. A 2 kg probe approaching a fixed
// wall at 2 m/s should rebound at 1 m/s when restitution is 0.5.
{
    const system = await createShaftCoupledSystem(module);
    const { world } = system;
    world.setSpringDamper();
    const wall = world.addBody({ mesh: sheet, fixed: true });
    const probe = world.addBody({ mass: 2, mesh: { ...tip, sweepRadius: 1 / 8 }, position: [gap, 0, 0] });
    for (const id of [wall, probe]) world.setOrientation(id, [0.5, 0.5, 0.5, 0.5]);
    world.setNsc({ friction: 0, recovery: 0, restitution: 0.5 });
    world.setVelocity(probe, [-2, 0, 0]);
    const copy = await createShaftCoupledSystem(module);
    copy.restore(system.checkpoint());
    for (const scene of [system, copy]) {
        scene.step(dt);
        near3(scene.world.state(probe).velocity, [1, 0, 0]);
        near3(scene.world.state(probe).angularVelocity, [0, 0, 0]);
        near(dt * scene.world.contactLoad(probe).force[0], 6);
    }
    assert.deepEqual(system.checkpoint(), copy.checkpoint());
}

// A sphere sees the swept surface even though it misses the bare triangle.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    world.addBody({ fixed: true, mesh: { ...sheet, sweepRadius: 1 / 8 } });
    world.addBody({ mesh: tip, position: [0, 0, 1 / 8] });
    assert.deepEqual(world.contacts(), []);
    world.addBody({ radius: 1 / 16, position: [-0.25, 0, gap] });
    const contacts = world.contacts();
    assert.equal(contacts.length, 1);
    assert.equal(contacts[0].depth, gap - 1 / 16 - 1 / 8);
    assert.equal(contacts[0].pointA[2], 1 / 8);
    assert.equal(contacts[0].pointB[2], gap - 1 / 16);
    world.step(dt);
}

// A gap inside the swept band does not hit the back of a face.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    world.addBody({ fixed: true, mesh: { positions: sheet.positions, indices: [0, 2, 1] } });
    world.addBody({ mesh: { ...tip, sweepRadius: 1 / 8 }, position: [0, 0, gap] });
    assert.deepEqual(world.contacts(), []);
}

// More than 2^24 candidate triangle pairs exceed the step's work budget.
// Reject the trial atomically, then allow the same scene with filtering.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    const triangles = Array(4097).fill([0, 1, 2]);
    world.addBody({ fixed: true, mesh: { ...tip, triangles, sweepRadius: 1 / 8 } });
    const other = world.addBody({ mesh: { ...tip, triangles }, position: [0, 0, gap] });
    const saved = world.checkpoint();
    assert.throws(() => world.contacts(), RangeError);
    assert.throws(() => world.step(dt), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
    world.setCollisionFilter(other, 0, 0);
    world.step(dt);
    near(world.time, dt);
}

// Zero uses the legacy wire format. Invalid dimensions must not consume
// a body ID or leave a partially initialized mesh behind.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    world.addBody({ mesh: sheet });
    const saved = world.checkpoint();
    world.reset();
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    world.addBody({ mesh: { ...sheet, sweepRadius: 0 } });
    assert.deepEqual(world.checkpoint(), saved);
    for (const sweepRadius of [-1, NaN, Infinity, -Infinity, null, false, "0", [], {}]) {
        assert.throws(() => world.addBody({ mesh: { ...tip, sweepRadius } }), RangeError);
    }
    const mesh = { ...tip, sweepRadius: 1 / 8 };
    assert.throws(() => world.addBody({ mesh, radius: 1 }), RangeError);
    assert.throws(() => world.addBody({ mesh, inertia: [0, 1, 2] }), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
    assert.equal(world.addBody({ mesh, position: [0, 0, gap] }), 1);
}

// Direct Wasm callers also receive validation before insertion.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const data = [...sheet.positions, ...sheet.indices];
    const ptr = wasm.mesh_values(data.length) >>> 0;
    new Float64Array(wasm.memory.buffer, ptr, data.length).set(data);
    const args = [1, 0, 0, 0, false, 1, 1, 1, 3, 1];
    for (const bad of [-1, NaN, Infinity]) assert.equal(wasm.add_mesh_body_with_sweep(...args, bad), -1);
    assert.equal(wasm.add_mesh_body(...args), 0);
    assert.equal(wasm.add_mesh_body_with_sweep(...args, 0.125), 1);
}

// Only the first triangles share space. The full Cartesian product of
// 4097² faces would exceed the per-step budget.
{
    function strip(points, stride) {
        const vertices = [], triangles = [];
        for (let i = 0; i < 4097; ++i) {
            const n = vertices.length;
            triangles.push([n, n + 1, n + 2]);
            for (const [x, y, z] of points) vertices.push([x + stride * i, y, z]);
        }
        return { vertices, triangles, sweepRadius: 1 / 16 };
    }
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    world.addBody({ fixed: true, mesh: strip([[-1,-1,0], [1,-1,0], [0,1,0]], -4) });
    world.addBody({ position: [0.125, 0, gap], mesh: strip(tip.vertices, 4) });
    const hits = world.contacts();
    assert.equal(hits.length, 1);
    near(hits[0].depth, -1 / 32);
    world.step(dt);
    near(world.time, dt);
}
