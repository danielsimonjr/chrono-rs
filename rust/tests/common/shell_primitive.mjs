// Replay rigid body fixtures on single triangles and two-face panels.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellRigidGroup } from "../../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, inertia = 0.025;
export const sweep = 1 / 32;
const smc = { model: "hooke", useMaterialProperties: false };
const surface = {
    sweepRadius: sweep, friction: 0.5,
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const settings = { ...surface, smc };
const velocity = [0.25, 0, -0.125];

function panel(shell, x) {
    const vertices = [[x - 1, -1, 0], [x + 1, -1, 0], [x, 1, 0]];
    shell.addTriangle(vertices.map(p => shell.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

export function pairedPanel(shell) {
    shell.setBendingModel("chrono");
    for (const [x, y] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) shell.addNode([x, y, 0]);
    for (const ids of [[0, 1, 2], [0, 2, 3]]) {
        shell.addTriangle(ids, { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
    }
}

function addBody(create, world, x, margin, y = 0, speed = velocity) {
    const id = create(world, x, margin, y);
    world.setInertia(id, [inertia, inertia, inertia]);
    world.setVelocity(id, speed);
    world.setMaterial(id, { friction: surface.friction });
    world.setSmcMaterial(id, surface.coefficients);
    return id;
}

async function scene(create, count = 1, index = 0, build = panel, bodies = [{ x: 0 }]) {
    const group = await createShellRigidGroup(module, count);
    group.world.setSmc(smc);
    for (const { x, y, speed } of bodies) addBody(create, group.world, x, 1 / 128, y, speed);
    build(group.shells[index], 0);
    return group;
}

function momentum(shell, nodes = 3) {
    const p = [0, 0, 0];
    for (let i = 0; i < nodes; i++) {
        const { velocity, mass } = shell.node(i);
        velocity.forEach((v, j) => p[j] += mass * v);
    }
    return p;
}

export function near(actual, expected, tolerance = 1e-12) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < tolerance, actual + " vs " + expected));
}

export async function replay({ create, contacts }, file, unloaded, total,
    { gapTolerance = 5e-9, tolerance = 1e-10, inspect, pairedPanel, bodies, rigidHits } = {}) {
    const group = await scene(create, 1, 0, pairedPanel, bodies);
    const nodes = pairedPanel ? 4 : 3;
    // Unload steps are indexed by rigid body, then by shell face.
    const unloadSteps = pairedPanel ? unloaded : [[unloaded]];
    assert.equal(unloadSteps.length, bodies?.length ?? 1);
    let first;
    const { world, shells: [shell] } = group;
    const csv = await readFile(file, "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    const impact = rigidHits !== undefined;
    if (impact) world.setMeshContactMode("scalar");
    const shellColumns = pairedPanel ? 26 + 26 * unloadSteps.length : 39;
    let active = 0, rigidCount = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, shellColumns + (impact ? 1 + 6 * unloadSteps.length : 0));
        assert.equal(row[0], step);
        if (impact && step === 80) {
            // The shell stays live while the rigid checkpoint restores
            // both bodies and the active contact manifold.
            const saved = world.checkpoint();
            const contactsBefore = world.contacts();
            assert.ok(contactsBefore.length > 1);
            world.reset();
            world.restore(saved);
            assert.deepEqual(world.checkpoint(), saved);
            assert.deepEqual(world.contacts(), contactsBefore);
            assert.equal(world.time, shell.time);
        }
        const p = momentum(shell, nodes);
        const records = unloadSteps.map((steps, id) => ({
            before: world.state(id), force: [0, 0, 0], torque: [0, 0, 0],
            byFace: Array(steps.length), mask: 0,
        }));
        const hits = contacts(group, 0, dt, settings);
        assert.equal(hits.length, row[1], `step ${step}`);
        for (const hit of hits) {
            const { pointA, pointB, normal, depth } = hit;
            const record = records[hit.body];
            assert.ok(record);
            const { before, byFace, force, torque } = record;
            assert.ok(hit.face >= 0 && hit.face < byFace.length);
            assert.equal(byFace[hit.face], undefined);
            byFace[hit.face] = hit;
            record.mask |= 1 << hit.face;
            assert.equal(hit.effectiveRadius, 0.1);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12);
            // The scalar solver rounds each witness independently to f32.
            const gap = normal.reduce((s, n, i) => s + n * (pointB[i] - pointA[i]), 0);
            assert.ok(depth < 0 && Math.abs(depth - gap) < gapTolerance);
            assert.equal(hit.force.every(v => v === 0), step >= unloadSteps[hit.body][hit.face]);
            const arm = pointB.map((v, i) => v - before.position[i]);
            inspect?.(step, arm, before.orientation);
            hit.force.forEach((f, i) => {
                const j = (i + 1) % 3, k = (i + 2) % 3;
                force[i] += f;
                torque[i] += arm[j] * hit.force[k] - arm[k] * hit.force[j];
            });
        }
        if (step === 0) first = hits[0];
        if (impact) {
            const rigid = world.contacts();
            assert.equal(rigid.length, row[shellColumns], `rigid count at step ${step}`);
            assert.ok(rigid.every(hit => hit.depth < 0));
            rigidCount += rigid.length;
        }
        assert.equal(group.step(dt, [settings], [false]), hits.length);
        active += hits.length;
        assert.equal(world.time, (step + 1) * dt);
        assert.equal(shell.time, world.time);
        near(momentum(shell, nodes), p.map((v, i) => v - dt * records.reduce((sum, r) => sum + r.force[i], 0)));
        // The group reports shell contacts only. The world reports the
        // additional rigid reactions about each pre-step center of mass.
        const reactions = impact ? records.map((_, id) => world.contactLoad(id)) : [];
        for (const [id, load] of reactions.entries()) {
            const { force, torque } = records[id];
            for (let i = 0; i < 3; i++) {
                force[i] += load.force[i];
                torque[i] += load.torque[i];
            }
        }
        let column = 2;
        function compare(vector, field = "state") {
            const limit = typeof tolerance === "number" ? tolerance : tolerance[field];
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= limit,
                    `step ${step}, column ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (let i = 0; i < nodes; i++) {
            const n = shell.node(i);
            compare(n.position);
            compare(n.velocity);
        }
        for (const [id, { before, force, torque, mask, byFace }] of records.entries()) {
            const body = world.state(id);
            near(body.velocity, before.velocity.map((v, i) => v + dt * force[i]));
            near(body.angularVelocity, before.angularVelocity.map((v, i) => v + dt * torque[i] / inertia));
            compare(body.position);
            compare(body.velocity, "velocity");
            compare(body.angularVelocity, "spin");
            compare(body.orientation);
            if (pairedPanel) assert.equal(mask, row[column++]);
            for (const hit of byFace) {
                compare(hit?.force ?? [0, 0, 0], "force");
                compare(hit?.pointB ?? [0, 0, 0], "witness");
            }
        }
        if (impact) {
            assert.equal(column, shellColumns);
            column++; // Rigid count checked at the incoming pose.
            const net = [0, 0, 0];
            for (const { force, torque } of reactions) {
                compare(force, "force");
                compare(torque, "torque");
                force.forEach((value, i) => net[i] += value);
            }
            near(net, [0, 0, 0]);
        }
        assert.equal(column, row.length);
    }
    assert.equal(active, total);
    if (impact) assert.equal(rigidCount, rigidHits);
    return first;
}

export async function filteredGroup({ create, contacts }) {
    const group = await scene(create, 2, 1);
    const { world, shells: [, shell] } = group;
    panel(shell, 4);
    world.addBody({ position: [0, 4, 0] });
    const id = addBody(create, world, 4, 0);
    assert.equal(id, 2);
    world.setCollisionFilter(id, 15);
    shell.setCollisionFilter(1, 1 << 15);
    assert.deepEqual(contacts(group, 0, dt, settings), []);
    assert.deepEqual(group.capsuleContacts(1, dt, settings), []);
    const hits = contacts(group, 1, dt, settings);
    assert.equal(hits.length, 1);
    const [hit] = hits;
    assert.equal(hit.face, 1);
    assert.equal(hit.body, id);
    world.setCollisionFilter(id, 15, 0xfffd);
    assert.deepEqual(contacts(group, 1, dt, settings), []);
    world.setCollisionFilter(id, 15, 1 << 1);
    assert.equal(group.step(dt, [settings, surface], [false, false]), 1);
    near(world.state(0).velocity, velocity);
    near(world.state(id).velocity, velocity.map((v, i) => v + dt * hit.force[i]));
    return hit;
}

export async function rollback({ create, contacts }) {
    const group = await scene(create, 2);
    const { world, shells } = group;
    shells[1].addNode([0, 0, 1]);
    const before = world.checkpoint();
    assert.throws(() => contacts(group, 2, dt, settings), RangeError);
    assert.throws(() => contacts(group, 0, 0, settings), RangeError);
    assert.throws(() => group.step(dt, [settings, surface], [false, false]), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    assert.ok(shells.every(m => m.time === 0));
    near(momentum(shells[0]), [0, 0, 0]);
}
