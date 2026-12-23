// Rigid-body NSC collision envelopes are detection distances, in metres.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, a + " != " + b);
const gap = 1 / 256;
const dt = 1 / 64;
const margin = 0.75 * gap;
const nsc = { friction: 0, restitution: 0, recovery: 1 };

// The suggested envelope 0.03 m and safe margin 0.01 m of ChSystemNSC (ChSystemNSC.cpp:41-42). A box or cylinder
// whose shortest half-extent does not exceed the margin takes the clamp of ChCollisionModelBullet.cpp:137 and :147.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const wide = world.addBody({ box: [1, 2, 0.5] });
    const plate = world.addBody({ box: [1, 0.02, 0.5] });
    const wheel = world.addBody({ cylinder: [0.5, 0.25] });
    const rod = world.addBody({ cylinder: [0.008, 1] });
    const capsule = world.addBody({ capsule: [0.25, 0.5] });
    for (const id of [wide, plate, wheel, rod, capsule]) assert.equal(world.collisionEnvelope(id), 0.03);
    assert.equal(world.meshBoxMargin(wide), 0.01);
    assert.equal(world.meshBoxMargin(plate), 0.1 * 0.02);
    assert.equal(world.meshCylinderMargin(wheel), 0.01);
    assert.equal(world.meshCylinderMargin(rod), 0.2 * 0.008);
    assert.throws(() => world.meshBoxMargin(capsule), RangeError);
}

{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const id = world.addBody({ radius: 0.5 });
    assert.equal(world.collisionEnvelope(id), 0.03);
    world.setCohesionImpulse(id, 0.25);
    const previous = world.checkpoint();
    world.setCollisionEnvelope(id, 0.0123456789);
    const saved = world.checkpoint();
    for (const bad of [undefined, null, false, "0", [], {}, -1, NaN, Infinity]) {
        assert.throws(() => world.setCollisionEnvelope(id, bad), RangeError);
    }
    for (const bad of [-1, 0.5, 1, 2 ** 32, "0"]) {
        assert.throws(() => world.setCollisionEnvelope(bad, margin), RangeError);
        assert.throws(() => world.collisionEnvelope(bad), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
    world.reset();
    world.restore(saved);
    assert.equal(world.collisionEnvelope(id), 0.0123456789);
    world.setCollisionEnvelope(id, 0.03);
    assert.deepEqual(world.checkpoint(), previous);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0.5);
    assert.equal(wasm.set_collision_envelope(id, margin), 1);
    for (const bad of [-1, NaN, Infinity]) assert.equal(wasm.set_collision_envelope(id, bad), 0);
    assert.equal(wasm.set_collision_envelope(id + 1, 0), 0);
    assert.ok(Number.isNaN(wasm.collision_envelope(id + 1)));
    assert.equal(wasm.collision_envelope(id), margin);
}

function checkWitnesses(world, floor, probe, bottom, top) {
    const hits = world.contacts();
    assert.equal(hits.length, 1);
    const [hit] = hits;
    assert.deepEqual([hit.a, hit.b].sort(), [floor, probe].sort());
    near(hit.depth, gap);
    near(hit.normal[2], hit.a === floor ? 1 : -1);
    near((hit.a === floor ? hit.pointA : hit.pointB)[2], bottom);
    near((hit.a === floor ? hit.pointB : hit.pointA)[2], top);
}

// No envelopes. A 2 kg ball arriving at 1 m/s rebounds at 0.5 m/s
// on the first step only for exact tangency with the coupled NSC solver.
const elastic = { friction: 0, recovery: 0, restitution: 0.5 };
for (const shape of [{ radius: 0.5 }, { box: [8, 4, 1] }]) {
    for (const [solver, material, separation, impulse] of [
        ["bb-contact", elastic, 0, 3],
        ["bb-contact", elastic, Number.EPSILON, 0],
        ["psor", elastic, 0, 0],
        ["bb-contact", null, 0, 0],
        ["psor", null, 0, 0],
    ]) {
        const world = await createSystem(module);
        world.setSpringDamper();
        world.setJointSolver("psor");
        world.setMeshContactMode("auto");
        world.setJointSolver(solver);
        world.setNsc(material);
        const support = world.addBody({ ...shape, fixed: true, position: [0, 0, -0.5] });
        const ball = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.5 + separation] });
        world.setCollisionEnvelope(support, 0);
        world.setCollisionEnvelope(ball, 0);
        world.setVelocity(ball, [0, 0, -1]);
        const hits = world.contacts();
        assert.equal(hits.length, impulse ? 1 : 0);
        if (impulse) near(hits[0].depth, 0);
        world.step(dt);
        near(dt * world.contactLoad(ball).force[2], impulse);
        near(world.state(ball).velocity[2], impulse / 2 - 1);
    }
}

// The scenes below start without envelopes, the C++ setting SetDefaultSuggestedEnvelope(0).
function addSharp(world, spec) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

// At the exact outer boundary the result must be the same when expanded
// bounding boxes touch on one axis and when they overlap on all axes.
for (const position of [[1.25, 0, 0], [0, 1.25, 0], [0.75, 1, 0]]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const a = addSharp(world, { fixed: true, radius: 0.5 });
    const b = addSharp(world, { position, radius: 0.5 });
    world.setNsc(nsc);
    for (const id of [a, b]) world.setCollisionEnvelope(id, 0.125);
    const hits = world.contacts();
    assert.equal(hits.length, 1);
    near(hits[0].depth, 0.25);
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    for (const solver of ["psor", "bb-contact"]) {
        for (const cohesive of [false, true]) {
            const sim = await create(module);
            sim.train?.addShaft({ inertia: 1 });
            const world = sim.world ?? sim;
            const floor = addSharp(world, { fixed: true, box: [8, 4, 1], position: [0, 0, -0.5] });
            const ball = addSharp(world, { mass: 2, radius: 0.5, position: [0, 0, 0.5 + gap] });
            world.setJointSolver(solver);
            world.setNsc(nsc);
            world.setCollisionEnvelope(floor, margin);
            assert.deepEqual(world.contacts(), []);
            // Sphere/box includes the exact outer boundary.
            world.setCollisionEnvelope(ball, gap - margin);
            checkWitnesses(world, floor, ball, 0, gap);
            world.setCollisionEnvelope(ball, margin);
            checkWitnesses(world, floor, ball, 0, gap);
            world.setNsc(null);
            assert.deepEqual(world.contacts(), []);
            world.setSmc();
            assert.deepEqual(world.contacts(), []);
            world.setSmc(null);
            world.setNsc(nsc);
            world.setCollisionFilter(ball, 0, 0);
            assert.deepEqual(world.contacts(), []);
            world.setCollisionFilter(ball);
            if (cohesive) {
                for (const id of [floor, ball]) world.setCohesionImpulse(id, 0.25);
            }
            world.setVelocity(ball, [0, 0, cohesive ? 0.0625 : -1]);

            // A closing sphere can travel exactly the remaining gap in one
            // step. A cohesive contact can arrest separation across that gap.
            const copy = await create(module);
            copy.restore(sim.checkpoint());
            for (const scene of [sim, copy]) {
                const rigid = scene.world ?? scene;
                assert.equal(rigid.collisionEnvelope(floor), margin);
                assert.equal(rigid.collisionEnvelope(ball), margin);
                checkWitnesses(rigid, floor, ball, 0, gap);
                scene.step(dt);
                near(rigid.state(ball).velocity[2], cohesive ? 0 : -gap / dt);
                near(rigid.state(ball).position[2], cohesive ? 0.5 + gap : 0.5);
                near(dt * rigid.contactLoad(ball).force[2], cohesive ? -0.125 : 1.5);
            }
            assert.deepEqual(copy.checkpoint(), sim.checkpoint());
        }
    }
}

// The detection band admits a mesh pair even without a physical sweep.
// Positive sweep radii move the two witnesses, but envelopes never do.
for (const radius of [0, gap]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const floor = addSharp(world, { fixed: true, mesh: {
        vertices: [[-1, -1, 0], [1, -1, 0], [0, 1, 0]], triangles: [[0, 1, 2]], sweepRadius: radius,
    } });
    const probe = addSharp(world, { position: [0, 0, gap + 2 * radius], mesh: {
        vertices: [[0, 0, 0], [-0.25, 0.25, 0.5], [0.25, 0.25, 0.5]],
        triangles: [[0, 1, 2]], sweepRadius: radius,
    } });
    world.setNsc(nsc);
    assert.deepEqual(world.contacts(), []);
    for (const id of [floor, probe]) world.setCollisionEnvelope(id, margin);
    checkWitnesses(world, floor, probe, radius, radius + gap);
    world.setVelocity(probe, [0, 0, -1]);
    world.step(dt);
    near(world.state(probe).velocity[2], -gap / dt);
}

// The entire envelope can live on a mesh. Its detection distance must
// not inflate the other body's reported radius or move either witness.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const floor = addSharp(world, { fixed: true, mesh: {
        vertices: [[-1, -1, 0], [1, -1, 0], [0, 1, 0]], triangles: [[0, 1, 2]],
    } });
    const ball = addSharp(world, { radius: 0.5, position: [0, 0, 0.5 + gap] });
    world.setCollisionEnvelope(floor, 2 * gap);
    world.setNsc(nsc);
    checkWitnesses(world, floor, ball, 0, gap);
    near(world.contacts()[0].effectiveRadius, 0.5);
}

const splitSheet = {
    vertices: [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]],
    triangles: [[0, 1, 2], [0, 2, 3]],
};

// Each convex triangle child in Bullet owns a separate seam witness.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    addSharp(world, { fixed: true, mesh: { ...splitSheet, sweepRadius: 2 * gap } });
    addSharp(world, { radius: 0.5, position: [0, 0, 0.5 + gap] });
    world.setNsc(nsc);
    for (const [solver, count, radius] of [["psor", 1, 0.5], ["bb-contact", 2, 0.1]]) {
        world.setJointSolver(solver);
        const hits = world.contacts();
        assert.equal(hits.length, count);
        for (const hit of hits) {
            near(hit.depth, -gap);
            near(hit.pointA[2], 2 * gap);
            near(hit.pointB[2], gap);
            near(hit.effectiveRadius, radius);
        }
    }
}

// The capsule end cap touches both triangles. The sweep is physical and
// remains in the witnesses, while the envelope only widens detection.
for (const depth of [-gap, 0, gap, 2 * gap]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const sweepRadius = 4 * gap;
    const floor = addSharp(world, { fixed: true, mesh: { ...splitSheet, sweepRadius } });
    const cap = addSharp(world, { capsule: [0.25, 0.5], position: [0, 0, 0.5 + sweepRadius + depth] });
    const envelope = depth > 0 ? 2 * gap : 0;
    world.setCollisionEnvelope(floor, envelope / 4);
    world.setCollisionEnvelope(cap, 3 * envelope / 4);
    for (const [solver, material, count, radius] of [
        ["bb-contact", nsc, 2, 0.1],
        ["psor", nsc, Number(depth < envelope), 0.25],
        ["bb-contact", null, Number(depth < 0), 0.25],
    ]) {
        world.setJointSolver(solver);
        world.setNsc(material);
        const hits = world.contacts();
        assert.equal(hits.length, count, `${solver}, NSC=${Boolean(material)}, depth=${depth}`);
        for (const hit of hits) {
            near(hit.normal[2], 1);
            near(hit.depth, depth);
            near(hit.pointA[2], sweepRadius);
            near(hit.pointB[2], sweepRadius + depth);
            near(hit.effectiveRadius, radius);
        }
    }
}
