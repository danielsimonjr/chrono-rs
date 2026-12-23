// Compare physical box support and swept mesh witnesses through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope and no margin unless a case sets them.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    if (spec.box !== undefined) world.setMeshBoxMargin(id, 0);
    if (spec.cylinder !== undefined) world.setMeshCylinderMargin(id, 0);
    return id;
}

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const e = 1 / 256;
const half = [0.25, 0.125, 0.1875];
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, a + " != " + b);

async function scene(sweepRadius, gap, tilt) {
    const world = await createSystem(module);
    world.setSpringDamper();
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const floor = addSharp(world, { fixed: true, mesh: {
        vertices: [[-4, -4, 0], [4, -4, 0], [0, 4, 0]], triangles: [[0, 1, 2]], sweepRadius,
    } });
    // In the tilted box's frame the sheet normal is [8, 4, -1] / 9.
    const support = tilt ? 43 / 144 : half[2];
    const box = addSharp(world, { mass: 2, box: half.map(v => 2 * v), position: [0, 0, support + sweepRadius + gap] });
    if (tilt) world.setOrientation(box, [2 / 3, 1 / 3, -2 / 3, 0]);
    function checkWitnesses() {
        const hits = world.contacts();
        assert.ok(hits.length > 0);
        for (const hit of hits) {
            assert.equal(hit.a, floor);
            assert.equal(hit.b, box);
            near(hit.normal[2], 1);
            near(hit.pointA[2], sweepRadius);
            near(hit.pointB[2], sweepRadius + hit.depth);
            const local = world.pointToLocal(box, hit.pointB);
            // A sharp witness lies inside all three slabs and touches at least one face.
            near(Math.max(...local.map((v, i) => Math.abs(v) - half[i])), 0);
        }
        const deepest = hits.reduce((a, b) => a.depth <= b.depth ? a : b);
        near(deepest.depth, gap);
        if (tilt) {
            const p = world.pointToLocal(box, deepest.pointB);
            near(p[0], -half[0]);
            near(p[1], -half[1]);
            near(p[2], half[2]);
        }
    }
    return { world, floor, box, checkWitnesses };
}

for (const tilt of [false, true]) {
    for (const sweep of [0, 4 * e]) {
        const { world, floor, box, checkWitnesses } = await scene(sweep, e, tilt);
        world.setCollisionEnvelope(floor, e / 2);
        world.setCollisionEnvelope(box, 1.5 * e);
        assert.deepEqual(world.contacts(), []);
        world.setNsc();
        for (const solver of ["psor", "bb-contact"]) {
            world.setJointSolver(solver);
            checkWitnesses();
        }
    }

    // The box clears the bare triangle but penetrates the swept surface.
    const { world, checkWitnesses } = await scene(4 * e, -e, tilt);
    checkWitnesses();
    world.setNsc();
    for (const solver of ["psor", "bb-contact"]) {
        world.setJointSolver(solver);
        checkWitnesses();
    }
}

{
    const { world, checkWitnesses } = await scene(4 * e, 0, false);
    world.setNsc();
    world.setJointSolver("bb-contact");
    checkWitnesses();
}

// Rounding removes m from each half extent and adds a sphere of radius m.
// In the tilted pose, the net reduction in support is (13/9 - 1) m = e.
{
    const { world, floor, box } = await scene(4 * e, -2 * e, true);
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, recovery: 0 });
    assert.equal(world.meshBoxMargin(box), 0);
    const deepest = system => Math.min(...system.contacts().map(hit => hit.depth));
    near(deepest(world), -2 * e);
    const sharp = world.checkpoint();
    const margin = 9 / 1024;
    world.setMeshBoxMargin(box, margin);
    assert.equal(world.meshBoxMargin(box), margin);
    near(deepest(world), -e);
    const saved = world.checkpoint();
    for (const bad of [undefined, null, false, "0", [], {}, -1, NaN, Infinity, half[1], half[2], 1]) {
        assert.throws(() => world.setMeshBoxMargin(box, bad), RangeError);
    }
    for (const id of [floor, -1, 0.5, 2, 2 ** 32, "1"]) {
        assert.throws(() => world.meshBoxMargin(id), RangeError);
        assert.throws(() => world.setMeshBoxMargin(id, 0), RangeError);
        assert.throws(() => world.setMeshBoxMargin(id, margin), RangeError);
    }
    assert.deepEqual(world.checkpoint(), saved);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setMeshContactMode("auto");
    replay.restore(saved);
    assert.equal(replay.meshBoxMargin(box), margin);
    assert.deepEqual(replay.contacts(), world.contacts());
    world.setMeshBoxMargin(box, 0);
    assert.deepEqual(world.checkpoint(), sharp);
    near(deepest(world), -2 * e);
    world.restore(saved);
    for (const sim of [world, replay]) {
        sim.setVelocity(box, [0, 0, -1]);
        sim.step(0.001);
    }
    assert.deepEqual(replay.contactLoad(box), world.contactLoad(box));
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
}

// A sphere touching the same box near a corner still sees sharp edges.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    const box = addSharp(world, { box: half.map(v => 2 * v), fixed: true });
    addSharp(world, { radius: 0.25, position: [0.375, 0.3125, 0] });
    world.setNsc();
    world.setJointSolver("bb-contact");
    const sharp = world.contacts();
    assert.ok(sharp.length > 0);
    world.setMeshBoxMargin(box, 0.09375);
    assert.deepEqual(world.contacts(), sharp);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const box = wasm.add_box(1, 0, 0, 0, false, 0.5, 0.25, 0.375);
    const ball = wasm.add_body(1, 0, 0, 0, false, 0.5);
    assert.equal(wasm.set_mesh_box_margin(box, 0.01), 1);
    for (const bad of [-1, NaN, Infinity, 0.125]) assert.equal(wasm.set_mesh_box_margin(box, bad), 0);
    assert.equal(wasm.mesh_box_margin(box), 0.01);
    for (const id of [ball, ball + 1]) {
        assert.equal(wasm.set_mesh_box_margin(id, 0), 0);
        assert.ok(Number.isNaN(wasm.mesh_box_margin(id)));
    }
}
