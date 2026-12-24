// Rounding a cylinder against a swept triangle changes its tilted rim support.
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
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-7, a + " != " + b);
const e = 1 / 256;
const sweepRadius = 4 * e;
const radius = 0.25;
const half = 0.1875;
const margin = 5 / 512;
const tilted = [2 / Math.sqrt(5), 0, 1 / Math.sqrt(5), 0];

async function scene(rotation, height) {
    const world = await createSystem(module);
    world.setSpringDamper();
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const floor = addSharp(world, { fixed: true, mesh: {
        vertices: [[-4, -4, 0], [4, -4, 0], [0, 4, 0]], triangles: [[0, 1, 2]], sweepRadius,
    } });
    const id = addSharp(world, { cylinder: [radius, 2 * half], mass: 2, position: [0, 0, height] });
    world.setOrientation(id, rotation);
    return { world, floor, id };
}

// Rotation places the cylinder axis along [4/5, 0, 3/5]. Rounding
// reduces its vertical support by (4/5 + 3/5 - 1) * margin = e.
const support = (4 * radius + 3 * half) / 5;
{
    const { world, floor, id } = await scene(tilted, support + sweepRadius - 2 * e);
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, recovery: 0 });
    const depth = () => Math.min(...world.contacts().map(c => c.depth));
    assert.equal(world.meshCylinderMargin(id), 0);
    near(depth(), -2 * e);
    const sharp = world.checkpoint();
    world.setMeshCylinderMargin(id, margin);
    assert.equal(world.meshCylinderMargin(id), margin);
    near(depth(), -e);
    const rounded = world.checkpoint();
    for (const bad of [undefined, null, "0", false, [], {}, -1, Infinity, NaN, half, radius, 1]) {
        assert.throws(() => world.setMeshCylinderMargin(id, bad), RangeError);
    }
    for (const bad of [floor, -1, 0.5, 2, 2 ** 32, "1"]) {
        assert.throws(() => world.meshCylinderMargin(bad), RangeError);
        assert.throws(() => world.setMeshCylinderMargin(bad, 0), RangeError);
        assert.throws(() => world.setMeshCylinderMargin(bad, margin), RangeError);
    }
    assert.deepEqual(world.checkpoint(), rounded);
    world.setMeshCylinderMargin(id, 0);
    assert.deepEqual(world.checkpoint(), sharp);
    world.restore(rounded);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setMeshContactMode("auto");
    replay.restore(rounded);
    for (const sim of [world, replay]) {
        assert.equal(sim.meshCylinderMargin(id), margin);
        sim.setVelocity(id, [0, 0, -1]);
        sim.step(0.001);
    }
    assert.deepEqual(replay.contactLoad(id), world.contactLoad(id));
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
}

// Neither the flat cap nor the barrel loses vertical support. Verify
// physical witness positions for an overlap and a positive NSC gap.
for (const [rotation, height] of [
    [[1, 0, 0, 0], half],
    [[0.5, 0.5, 0.5, 0.5], radius],
    [tilted, support - e],
]) {
    for (const gap of [-e, e]) {
        const { world, floor, id } = await scene(rotation, height + sweepRadius + gap);
        world.setMeshCylinderMargin(id, margin);
        world.setCollisionEnvelope(floor, e / 2);
        world.setCollisionEnvelope(id, 1.5 * e);
        for (const solver of [null, "psor", "bb-contact"]) {
            if (solver) {
                world.setNsc();
                world.setJointSolver(solver);
            }
            const hits = world.contacts();
            if (!solver && gap > 0) {
                assert.deepEqual(hits, []);
                continue;
            }
            assert.ok(hits.length > 0, `${rotation}, ${gap}, ${solver}`);
            for (const hit of hits) {
                near(hit.depth, gap);
                near(hit.normal[2], 1);
                near(hit.pointA[2], sweepRadius);
                near(hit.pointB[2], sweepRadius + gap);
                if (rotation === tilted) {
                    const [x, y, z] = world.pointToLocal(id, hit.pointB);
                    near(Math.hypot(x, y), radius - margin / 5);
                    near(z, -half + e);
                }
            }
        }
    }
}

// The radius is the stricter limit for a tall cylinder.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_cylinder(1, 0, 0, 0, false, radius, 1);
    const box = wasm.add_box(1, 0, 0, 0, false, 1, 1, 1);
    assert.equal(wasm.set_mesh_cylinder_margin(id, 0.01), 1);
    for (const bad of [-1, NaN, Infinity, radius]) assert.equal(wasm.set_mesh_cylinder_margin(id, bad), 0);
    assert.equal(wasm.mesh_cylinder_margin(id), 0.01);
    for (const bad of [box, box + 1]) {
        assert.equal(wasm.set_mesh_cylinder_margin(bad, 0), 0);
        assert.ok(Number.isNaN(wasm.mesh_cylinder_margin(bad)));
    }
}
