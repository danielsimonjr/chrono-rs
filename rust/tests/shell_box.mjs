// Motion and contact impulses of a tilted, rounded box on a swept BST shell.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellRigidGroup } from "../web/chrono.mjs";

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

function addBox(world, x, margin) {
    // Tilt makes the lowest corner's vertical support 5/3 of its core half length.
    const z = (0.125 - margin) * (5 / 3) + margin;
    const id = world.addBody({ mass: 1, box: [0.25, 0.25, 0.25], position: [x, 0, z] });
    world.setMeshBoxMargin(id, margin);
    world.setOrientation(id, [2, 1, 1, 0].map(v => v / Math.sqrt(6)));
    world.setInertia(id, [inertia, inertia, inertia]);
    world.setVelocity(id, velocity);
    world.setMaterial(id, { friction: surface.friction });
    world.setSmcMaterial(id, surface.coefficients);
    return id;
}

async function scene(count = 1, index = 0) {
    const group = await createShellRigidGroup(module, count);
    group.world.setSmc(smc);
    addBox(group.world, 0, 1 / 128);
    panel(group.shells[index], 0);
    return group;
}

function momentum(shell) {
    const p = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
        const { velocity, mass } = shell.node(i);
        velocity.forEach((v, j) => p[j] += mass * v);
    }
    return p;
}

function near(actual, expected, tolerance = 1e-12) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < tolerance, actual + " vs " + expected));
}

{
    const group = await scene();
    const { world, shells: [shell] } = group;
    const csv = await readFile(new URL("./shell-box.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let active = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, 39);
        assert.equal(row[0], step);
        const p = momentum(shell), before = world.state(0);
        const hits = group.boxContacts(0, dt, settings);
        assert.equal(hits.length, row[1], `step ${step}`);
        const force = [0, 0, 0], torque = [0, 0, 0];
        for (const hit of hits) {
            const { pointA, pointB, normal, depth } = hit;
            assert.equal(hit.face, 0);
            assert.equal(hit.body, 0);
            assert.equal(hit.effectiveRadius, 0.1);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12);
            const gap = normal.reduce((s, n, i) => s + n * (pointB[i] - pointA[i]), 0);
            assert.ok(depth < 0 && Math.abs(depth - gap) < 5e-9);
            assert.equal(hit.force.every(v => v === 0), step >= 145 && step < 153);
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
            near(hits[0].pointA, [-5 / 128, 5 / 128, d], 2e-8);
            near(hits[0].pointB, [-5 / 128, 5 / 128, 0], 2e-8);
            near(force, [-1.125, 0, 4.125]);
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
        function compare(vector) {
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= 1e-10,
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
        compare(hits[0]?.pointB ?? [0, 0, 0]);
        assert.equal(column, row.length);
    }
    assert.equal(active, 153);
}

{
    const group = await scene(2, 1);
    const { world, shells: [, shell] } = group;
    panel(shell, 4);
    world.addBody({ position: [0, 4, 0] });
    const id = addBox(world, 4, 0);
    assert.equal(id, 2);
    world.setCollisionFilter(id, 15);
    shell.setCollisionFilter(1, 1 << 15);
    assert.deepEqual(group.boxContacts(0, dt, settings), []);
    assert.deepEqual(group.capsuleContacts(1, dt, settings), []);
    const hits = group.boxContacts(1, dt, settings);
    assert.equal(hits.length, 1);
    const [hit] = hits;
    assert.equal(hit.face, 1);
    assert.equal(hit.body, id);
    near(hit.pointB, [4 - 1 / 24, 1 / 24, 0]);
    assert.ok(Math.abs(hit.depth + d) < 1e-12);
    world.setCollisionFilter(id, 15, 0xfffd);
    assert.deepEqual(group.boxContacts(1, dt, settings), []);
    world.setCollisionFilter(id, 15, 1 << 1);
    assert.equal(group.step(dt, [settings, surface], [false, false]), 1);
    near(world.state(0).velocity, velocity);
    near(world.state(id).velocity, velocity.map((v, i) => v + dt * hit.force[i]));
}

{
    const group = await scene(2);
    const { world, shells } = group;
    shells[1].addNode([0, 0, 1]);
    const before = world.checkpoint();
    assert.throws(() => group.boxContacts(2, dt, settings), RangeError);
    assert.throws(() => group.boxContacts(0, 0, settings), RangeError);
    assert.throws(() => group.step(dt, [settings, surface], [false, false]), RangeError);
    assert.deepEqual(world.checkpoint(), before);
    assert.ok(shells.every(m => m.time === 0));
    near(momentum(shells[0]), [0, 0, 0]);
}
