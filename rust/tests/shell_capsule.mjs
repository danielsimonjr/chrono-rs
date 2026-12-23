// Motion and contact impulses of a rigid capsule on a swept BST shell.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellRigidGroup, createShellSphereGroup } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32, inertia = 0.025;
const smc = { model: "hooke", useMaterialProperties: false };
const surface = {
    sweepRadius: d, friction: 0.5,
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const settings = { ...surface, smc };
const velocity = [0.25, 0, -0.125];

function panel(shell, x) {
    const vertices = [[x - 1, -1, 0], [x + 1, -1, 0], [x, 1, 0]];
    shell.addTriangle(vertices.map(p => shell.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

function capsule(world, position) {
    const id = world.addBody({ mass: 1, capsule: [0.125, 0.25], position });
    world.setInertia(id, [inertia, inertia, inertia]);
    world.setVelocity(id, velocity);
    world.setMaterial(id, { friction: surface.friction });
    world.setSmcMaterial(id, surface.coefficients);
    return id;
}

async function scene({ count = 1, index = 0, factory = createShellRigidGroup, horizontal = false } = {}) {
    const group = await factory(module, count);
    group.world.setSmc(smc);
    // The closed-form checks use the analytic path; replay selects the Bullet path of the generator.
    group.world.setMeshContactMode("auto");
    const id = capsule(group.world, [0, 0, horizontal ? 0.125 : 0.25]);
    if (horizontal) {
        group.world.setMeshContactMode("scalar");
        group.world.setOrientation(id, [Math.cos(Math.PI / 4), -Math.sin(Math.PI / 4), 0, 0]);
    }
    panel(group.shells[index], 0);
    return group;
}

function momentum(shell, first = 0) {
    const p = [0, 0, 0];
    for (let i = first; i < first + 3; i++) {
        const { velocity, mass } = shell.node(i);
        velocity.forEach((v, j) => p[j] += mass * v);
    }
    return p;
}

function near(actual, expected) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, actual + " vs " + expected));
}

for (const horizontal of [false, true]) {
    const group = await scene({ horizontal });
    // shell-rigid-mesh.sh runs ChSystemSMC with the Bullet collision system in both cases.
    group.world.setMeshContactMode("scalar");
    const { world, shells: [shell] } = group;
    const file = horizontal ? "./shell-horizontal.csv" : "./shell-capsule.csv";
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    // The scalar algorithm rounds the two witnesses independently to f32.
    // The scalar algorithm rounds the two witnesses independently to f32 (gap error 4.2e-9 upright).
    const gapTolerance = 7e-9;
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let active = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, horizontal ? 39 : 36);
        assert.equal(row[0], step);
        const p = momentum(shell), before = world.state(0);
        const hits = group.capsuleContacts(0, dt, settings);
        assert.equal(hits.length, row[1], `step ${step}`);
        const force = [0, 0, 0], torque = [0, 0, 0];
        for (const hit of hits) {
            const { pointA, pointB, normal, depth } = hit;
            assert.equal(hit.face, 0);
            assert.equal(hit.body, 0);
            assert.equal(hit.effectiveRadius, 0.1);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12);
            const gap = normal.reduce((s, n, i) => s + n * (pointB[i] - pointA[i]), 0);
            assert.ok(depth < 0 && Math.abs(depth - gap) < gapTolerance);
            if (horizontal) assert.equal(hit.force.every(v => v === 0), step >= 160 && step < 168);
            const arm = pointB.map((v, i) => v - before.position[i]);
            hit.force.forEach((f, i) => {
                const j = (i + 1) % 3, k = (i + 2) % 3;
                force[i] += f;
                torque[i] += arm[j] * hit.force[k] - arm[k] * hit.force[j];
            });
        }
        if (step === 0) {
            near(hits[0].normal, [0, 0, 1]);
            assert.equal(hits[0].depth, -d);
            near(hits[0].pointA, [0, 0, d]);
            near(hits[0].pointB, [0, 0, 0]);
            near(force, [-1.125, 0, 4.125]);
            const arm = horizontal ? 0.125 : 0.25;
            near(torque, [0, 1.125 * arm, 0]);
        }
        assert.equal(group.step(dt, [settings], [false]), hits.length);
        active += hits.length;
        assert.equal(world.time, (step + 1) * dt);
        assert.equal(shell.time, world.time);
        const body = world.state(0);
        near(momentum(shell), p.map((v, i) => v - dt * force[i]));
        near(body.velocity, before.velocity.map((v, i) => v + dt * force[i]));
        near(body.angularVelocity, before.angularVelocity.map((v, i) => v + dt * torque[i] / inertia));
        let column = 2;
        // Both cases replay the Bullet path of the generator to 1e-10.
        function compare(vector) {
            const tolerance = 1e-10;
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= tolerance,
                    `step ${step}, column ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (let i = 0; i < 3; i++) {
            const n = shell.node(i);
            compare(n.position);
            compare(n.velocity);
        }
        compare(body.position);
        compare(body.velocity);
        compare(body.angularVelocity);
        compare(body.orientation);
        compare(force);
        if (horizontal) compare(hits[0]?.pointB ?? [0, 0, 0]);
        assert.equal(column, row.length);
    }
    assert.equal(active, horizontal ? 168 : 167);
}

{
    // The capsule axis (0.6,0,0.8) shifts the center of the lower cap 0.075 m left.
    const group = await scene({ count: 2, index: 1 });
    const { world, shells } = group;
    panel(shells[1], 4);
    world.addBody({ position: [0, 4, 0] });
    const id = capsule(world, [4, 0, 0.225]);
    assert.equal(id, 2);
    world.setOrientation(id, [Math.sqrt(0.9), 0, Math.sqrt(0.1), 0]);
    assert.deepEqual(group.capsuleContacts(0, dt, settings), []);
    const hits = group.capsuleContacts(1, dt, settings);
    assert.equal(hits.length, 2);
    const hit = hits.find(h => h.body === id);
    assert.equal(hit.face, 1);
    near(hit.pointA, [3.925, 0, d]);
    near(hit.pointB, [3.925, 0, 0]);
    near(hit.normal, [0, 0, 1]);
    assert.ok(Math.abs(hit.depth + d) < 1e-12);
    near(hit.force, [-1.125, 0, 4.125]);
    assert.equal(group.step(dt, [settings, surface], [false, false]), 2);
    near(world.state(id).angularVelocity, [0, 0.5625 * dt / inertia, 0]);
    near(momentum(shells[1], 3), hit.force.map(v => -dt * v));
}

{
    const legacy = await scene({ factory: createShellSphereGroup });
    assert.deepEqual(legacy.sphereContacts(0, dt, settings), []);
    assert.equal(legacy.step(dt, [settings], [false]), 0);
    const group = await scene();
    const { world, shells: [shell] } = group;
    assert.deepEqual(group.sphereContacts(0, dt, settings), []);
    assert.deepEqual(group.rigidMeshContacts(0, dt, settings), []);
    world.setCollisionFilter(0, 15);
    shell.setCollisionFilter(1, 0x7fff);
    assert.deepEqual(group.capsuleContacts(0, dt, settings), []);
    shell.setCollisionFilter(1);
    world.setCollisionFilter(0, 15, 0xfffd);
    assert.equal(group.step(dt, [settings], [false]), 0);
    near(world.state(0).velocity, velocity);
    world.setCollisionFilter(0, 15, 1 << 1);
    assert.equal(group.capsuleContacts(0, dt, settings).length, 1);
}

{
    const group = await scene({ count: 2 });
    const { world, shells } = group;
    shells[1].addNode([0, 0, 1]);
    const before = world.checkpoint();
    assert.throws(() => group.capsuleContacts(2, dt, settings), RangeError);
    assert.throws(() => group.capsuleContacts(0, 0, settings), RangeError);
    assert.throws(() => group.step(dt, [settings, surface], [false, false]), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    assert.ok(shells.every(m => m.time === 0));
    near(momentum(shells[0]), [0, 0, 0]);
}
