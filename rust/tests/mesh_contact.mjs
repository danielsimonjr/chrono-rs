// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem, parseObj } from "../web/chrono.mjs";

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
const dt = 0.001;
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-10, a + " != " + b);
function near3(actual, expected) {
    assert.equal(actual.length, 3);
    expected.forEach((x, i) => near(actual[i], x));
}
const obj = await parseObj(module, "v -1 -1 0\nv 1 -1 0\nv 1 1 0\nv -1 1 0\nf 1 2 3 4");
const vertices = [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]];
const triangles = [[0, 1, 2], [0, 2, 3]];
const sheet = { vertices, triangles };
const flat = { positions: vertices.flat(), indices: triangles.flat() };

// The sphere lies directly over the shared diagonal. Its one contact
// points from the sheet toward the sphere in either insertion order.
for (const side of [1, -1]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const plane = { fixed: true, mesh: obj, position: [1, 2, 3] };
    const sphere = { mass: 2, radius: 0.5, position: [1, 2, 3 + side * 0.375] };
    const ids = (side > 0 ? [plane, sphere] : [sphere, plane]).map(body => addSharp(world, body));
    const [base, ball] = side > 0 ? ids : ids.reverse();
    const contacts = world.contacts();
    assert.equal(contacts.length, 1);
    const [hit] = contacts;
    assert.deepEqual([hit.a, hit.b], [base, ball]);
    near(hit.depth, -0.125);
    near(hit.effectiveRadius, 0.5);
    near3(hit.normal, [0, 0, side]);
    near3(hit.pointA, [1, 2, 3]);
    near3(hit.pointB, [1, 2, 3 - side * 0.125]);
    world.step(dt);
    near3(world.contactLoad(base).force, [0, 0, -side * 1250]);
    near3(world.state(ball).velocity, [0, 0, side * 0.625]);
}

// SCM uses the body surface unless given its own geometry. The override
// raises the plate clear of the soil without changing the rigid body.
for (const override of [false, true]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const body = addSharp(world, { fixed: true, position: [0, 0, -0.0625], mesh: sheet });
    const raised = { vertices: vertices.map(([x, y]) => [x, y, 0.125]), triangles };
    world.setScm({
        origin: [-0.125, -0.125, 0], columns: 3, rows: 3, spacing: 0.125,
        bodies: [override ? { body, mesh: raised } : body], soil: { kPhi: 1024, n: 1 },
    });
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.setMeshContactMode("auto");
    replay.restore(world.checkpoint());
    for (const sim of [world, replay]) {
        sim.step(dt);
        near3(sim.scmLoad(body).force, [0, 0, override ? 0 : 9]);
        near(sim.scmNode(1, 1).level, override ? 0 : -0.0625);
    }
    assert.deepEqual(replay.checkpoint(), world.checkpoint());
}

// A box straddles both triangles. The interior diagonal does not add
// extra supports or torques, even if the vertices were exported twice.
for (const side of [1, -1]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const box = addSharp(world, { mass: 2, box: [0.5, 0.5, 0.5], position: [0, 0, side * 0.1875] });
    const positions = Float32Array.from([...flat.positions, ...flat.positions]);
    const indices = Uint16Array.of(0, 1, 2, 4, 6, 7);
    const base = addSharp(world, { fixed: true, mesh: { positions, indices } });
    positions.fill(0);
    indices.fill(0);
    const contacts = world.contacts();
    assert.equal(contacts.length, 4);
    for (const hit of contacts) {
        assert.deepEqual([hit.a, hit.b], [base, box]);
        near(hit.depth, -0.0625);
        near3(hit.normal, [0, 0, side]);
        near3(hit.pointA.map(Math.abs), [0.25, 0.25, 0]);
    }
    world.step(dt);
    near3(world.contactLoad(box).force, [0, 0, side * 2500]);
    near3(world.state(box).angularVelocity, [0, 0, 0]);
}

// Cycle the axes so the sheet is a YZ wall. The side of a horizontal
// roller spans the diagonal, a cylinder end touches at four rim points,
// and a zero-length capsule has the single contact of a sphere.
const cycle = [0.5, 0.5, 0.5, 0.5];
for (const [shape, count] of [
    [{ capsule: [0.5, 1] }, 2], [{ cylinder: [0.5, 1] }, 2],
    [{ cylinder: [0.5, 1] }, 4], [{ capsule: [0.5, 0] }, 1],
]) {
    for (const nsc of [false, true]) {
        const side = nsc ? -1 : 1;
        const world = await createSystem(module);
        world.setSpringDamper();
        world.setJointSolver("psor");
        world.setMeshContactMode("auto");
        const roller = addSharp(world, { ...shape, mass: 2, position: [2 + side * 0.375, 3, 4] });
        const wall = addSharp(world, { mesh: sheet, mass: 4, position: [2, 3, 4] });
        world.setOrientation(wall, cycle);
        if (count === 4) world.setOrientation(roller, cycle);
        world.setVelocity(wall, [side * 0.5, 0, 0]);
        world.setVelocity(roller, [-side * 0.5, 0, 0]);
        if (nsc) world.setNsc({ friction: 0, recovery: 0, restitution: 0.5 });
        const contacts = world.contacts();
        assert.equal(contacts.length, count);
        for (const hit of contacts) {
            assert.deepEqual([hit.a, hit.b], [wall, roller]);
            near(hit.depth, -0.125);
            near3(hit.normal, [side, 0, 0]);
            const [x, y, z] = hit.pointA;
            near(x, 2);
            near3(hit.pointB, [x - side * 0.125, y, z]);
            near(Math.hypot(y - 3, z - 4), count === 1 ? 0 : 0.5);
            if (count === 2) near(y, 3);
        }
        const replay = await createSystem(module);
        replay.setSpringDamper();
        replay.setJointSolver("psor");
        replay.setMeshContactMode("auto");
        replay.restore(world.checkpoint());
        // Penalty uses one 1250 N spring and 10 N of damping per point.
        // NSC gives 2 N·s from the relative speed and reduced mass of 4/3 kg.
        const impulse = nsc ? 2 : count * 1260 * dt;
        for (const sim of [world, replay]) {
            sim.step(dt);
            const measured = sim.contactLoad(roller).force[0] * dt;
            assert.ok(Math.abs(measured - side * impulse) < 1e-6);
            assert.ok(Math.abs(sim.state(wall).velocity[0] - side * (0.5 - impulse / 4)) < 1e-6);
            assert.ok(Math.abs(sim.state(roller).velocity[0] - side * (impulse / 2 - 0.5)) < 1e-6);
            assert.ok(Math.hypot(...sim.state(roller).angularVelocity) < 1e-6);
        }
        assert.deepEqual(replay.checkpoint(), world.checkpoint());
    }
}

// A rotated, subdivided plane supports both curved shapes at once.
// Moving the grid edges relative to the rollers cannot change the loads.
for (const n of [1, 2, 5, 12]) {
    const vertices = [], triangles = [];
    for (let i = 0; i <= n; ++i) for (let j = 0; j <= n; ++j) {
        const a = vertices.length;
        vertices.push([2 * i / n - 1, 2 * j / n - 1, 0]);
        if (!i || !j) continue;
        const b = a - 1, c = a - (n + 1), d = c - 1;
        if ((i + j) % 2) triangles.push([a, b, c], [b, c, d]);
        else triangles.push([a, b, d], [d, a, c]);
    }
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const floor = addSharp(world, { fixed: true, mesh: { vertices, triangles } });
    world.setOrientation(floor, [0.8, 0, 0.6, 0]);
    const add = (kind, x) => {
        const position = world.pointToWorld(floor, [x, 0.11, 0.1875]);
        const id = addSharp(world, { position, [kind]: [0.25, 0.75] });
        world.setOrientation(id, [0.8, 0.8, 0.6, -0.6]);
        return id;
    };
    const bodies = [add("cylinder", -0.375), add("capsule", 0.375)];
    const contacts = world.contacts();
    world.step(dt);
    for (const id of bodies) {
        assert.equal(contacts.filter(hit => hit.b === id).length, 2);
        near3(world.contactLoad(id).force, [1200, 0, 350]);
        near3(world.contactLoad(id).torque, [0, 0, 0]);
    }
}

// An off-center load on a moving mesh tests independent mass and principal
// moments. Both geometry and dynamics must survive an exact restart.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const body = addSharp(world, { mesh: sheet, mass: 4, inertia: [4, 5, 6] });
    addSharp(world, { fixed: true, position: [0.5, 0, 0.375], radius: 0.5 });
    world.step(dt);
    near3(world.contactLoad(body).torque, [0, 625, 0]);
    near3(world.state(body).velocity, [0, 0, -0.3125]);
    near3(world.state(body).angularVelocity, [0, 0.125, 0]);
    const saved = world.checkpoint();
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.setMeshContactMode("auto");
    replay.restore(saved);
    assert.deepEqual(replay.checkpoint(), saved);
    assert.deepEqual(replay.contacts(), world.contacts());
    for (let i = 0; i < 5; ++i) {
        for (const sim of [world, replay]) sim.step(dt);
        assert.deepEqual(replay.contactLoad(body), world.contactLoad(body));
        assert.deepEqual(replay.checkpoint(), world.checkpoint());
    }
}

// Cycle the local axes to rotate the XY sheet into a YZ wall. A normal
// impact at 2 m/s with restitution 0.5 should rebound at 1 m/s.
{
    const sim = await createShaftCoupledSystem(module);
    const { world } = sim;
    const wall = addSharp(world, { fixed: true, mesh: flat, position: [3, 1, 2] });
    world.setOrientation(wall, [0.5, 0.5, 0.5, 0.5]);
    const ball = addSharp(world, { position: [3.375, 1, 2], radius: 0.5 });
    world.setCollisionFilter(wall, 0, 0);
    assert.deepEqual(world.contacts(), []);
    world.setCollisionFilter(wall, 0, 1);
    near3(world.contacts()[0].normal, [1, 0, 0]);
    world.setNsc({ friction: 0, recovery: 0, restitution: 0.5 });
    world.setVelocity(ball, [-2, 0, 0]);
    const copy = await createShaftCoupledSystem(module);
    copy.restore(sim.checkpoint());
    for (const scene of [sim, copy]) {
        scene.step(dt);
        near3(scene.world.state(ball).velocity, [1, 0, 0]);
    }
    assert.deepEqual(copy.checkpoint(), sim.checkpoint());
}

// A rejected shape must not consume an ID, change other bodies or leave a
// partially initialized collision surface behind.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    addSharp(world, { fixed: true, mesh: flat });
    const saved = world.checkpoint();
    for (const invalid of [
        { radius: 1 }, { box: [1, 1, 1] }, { cylinder: [1, 1] }, { capsule: [1, 0] },
        { fixed: 1 }, { mass: 0 }, { mass: Infinity }, { position: [NaN, 0, 0] },
        ...[null, [1, 2], [1, 0, 1], [-1, 1, 1], [1, 2, NaN]].map(inertia => ({ inertia })),
        ...[null, [], {}, { ...sheet, positions: flat.positions }, { vertices, triangles: [] },
            { vertices: vertices.with(0, [0, 0]), triangles }, { vertices, triangles: [[0, 1, 2, 3]] },
            { ...flat, positions: flat.positions.with(0, Infinity) }, { ...flat, positions: new Float64Array(12) },
            { ...flat, positions: new Float32Array(3 * (2 ** 16 + 1)) },
            { ...flat, indices: new Uint32Array(3 * (2 ** 16 + 1)) },
            ...[[0, 1], [0, 0, 1], [0, -1, 1], [0, 1, 4], [0, 1, 1.5], [0, 1, 2 ** 32 + 2],
                [0, "1", 2]].map(indices => ({ ...flat, indices })),
        ].map(mesh => ({ mesh })),
    ]) assert.throws(() => addSharp(world, { mesh: flat, ...invalid }), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
    assert.throws(() => world.state(1), RangeError);
    assert.equal(addSharp(world, { radius: 0.5, position: [0, 0, 0.5] }), 1);
    assert.deepEqual(world.contacts(), []);
}

// With no sweep radius, overlapping sheets have no penetrating contact band.
for (const shape of [{ mesh: sheet }, { mesh: flat }]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    addSharp(world, { fixed: true, mesh: sheet });
    const other = addSharp(world, shape);
    if (shape.mesh === sheet) world.setOrientation(other, [0.5, 0.5, 0.5, 0.5]);
    assert.deepEqual(world.contacts(), []);
    world.step(dt);
    near(world.time, dt);
    world.setCollisionFilter(other, 0, 0);
    world.step(dt);
    near(world.time, 2 * dt);
}

// Load the authored chassis surface by its full collision Filename. These
// positions use the chassis reference frame, including its offset from COM.
const asset = name => readFile(new URL("../../data/" + name, import.meta.url), "utf8");
for (const [folder, model, roof, recess] of [
    ["truck", "truck", [-4, 0, 4.023495], [-0.4, 0, 3.7]],
    ["VW_microbus", "van", [-3.276608, 0, 1.782964], [-1.1, 0.975, 1.4]],
]) {
    const text = await asset(`vehicle/${folder}/json/${model}_Chassis.json`);
    const filename = JSON.parse(text).Contact.Shapes[0].Filename;
    const obj = await asset(filename);
    const parts = { [filename]: obj };
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setJointSolver("psor");
    world.setMeshContactMode("auto");
    const empty = world.checkpoint();
    for (const invalid of [undefined, {}, null, [], { [filename.slice(8)]: obj }, { [filename]: "bad OBJ" },
        { [filename]: 1 }, { [filename]: "" }, { [filename]: obj + "\0" }, { ...parts, "": obj }]) {
        assert.throws(() => world.addChassis(text, { parts: invalid }), RangeError);
    }
    assert.throws(() => world.addChassis(text + "\0", { parts }), RangeError);
    assert.deepEqual(world.checkpoint(), empty);
    const pose = { fixed: true, position: [3, 2, -1], rotation: [0.5, 0.5, 0.5, 0.5] };
    const transform = ([x, y, z]) => [3 + z, 2 + x, -1 + y];
    const { body, reference } = world.addChassis(text, { ...pose, parts });
    assert.equal(body, 0);
    near3(world.pointToWorld(body, reference.position), pose.position);
    assert.deepEqual(world.surfaceSettings(body).material,
        { friction: 0.7, restitution: 0.1, stiffness: 2e5, damping: 40 });
    // Each recess lies inside the convex hull and outside the real shell.
    addSharp(world, { radius: 0.01, position: transform(recess) });
    assert.deepEqual(world.contacts(), []);
    const position = transform(roof);
    position[0] += 0.025;
    const ball = addSharp(world, { radius: 0.05, position });
    const contacts = world.contacts();
    assert.equal(contacts.length, 1);
    const [hit] = contacts;
    assert.deepEqual([hit.a, hit.b], [body, ball]);
    near3(hit.pointA, transform(roof));
    near3(hit.normal, [1, 0, 0]);
    near(hit.depth, -0.025);
    const replay = await createSystem(module);
    replay.setSpringDamper();
    replay.setJointSolver("psor");
    replay.setMeshContactMode("auto");
    replay.restore(world.checkpoint());
    for (const sim of [world, replay]) {
        sim.step(dt);
        near(sim.state(ball).velocity[0], (2e5 + 1e4) / 2 * 0.025 * dt);
    }
    assert.deepEqual(world.checkpoint(), replay.checkpoint());
    for (const supplied of [undefined, {}, parts]) {
        world.reset();
        const bare = world.addChassis(text, { ...pose, parts: supplied, omitContact: true });
        assert.deepEqual(world.surfaceSettings(bare.body).material, {});
        addSharp(world, { radius: 0.05, position });
        assert.deepEqual(world.contacts(), []);
    }
}
