// Replay the box and cylinder fixtures from shell-rigid-mesh.sh.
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

function addBody(create, world, x, margin) {
    const id = create(world, x, margin);
    world.setInertia(id, [inertia, inertia, inertia]);
    world.setVelocity(id, velocity);
    world.setMaterial(id, { friction: surface.friction });
    world.setSmcMaterial(id, surface.coefficients);
    return id;
}

async function scene(create, count = 1, index = 0, build = panel) {
    const group = await createShellRigidGroup(module, count);
    group.world.setSmc(smc);
    addBody(create, group.world, 0, 1 / 128);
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
    { gapTolerance = 5e-9, tolerance = 1e-10, inspect, pairedPanel } = {}) {
    const group = await scene(create, 1, 0, pairedPanel);
    const nodes = pairedPanel ? 4 : 3;
    const unloadSteps = pairedPanel ? unloaded : [unloaded];
    let first;
    const { world, shells: [shell] } = group;
    const csv = await readFile(file, "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let active = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, pairedPanel ? 52 : 39);
        assert.equal(row[0], step);
        const p = momentum(shell, nodes), before = world.state(0);
        const hits = contacts(group, 0, dt, settings);
        assert.equal(hits.length, row[1], `step ${step}`);
        const force = [0, 0, 0], torque = [0, 0, 0];
        const byFace = Array(unloadSteps.length);
        let mask = 0;
        for (const hit of hits) {
            const { pointA, pointB, normal, depth } = hit;
            assert.ok(hit.face >= 0 && hit.face < byFace.length);
            assert.equal(byFace[hit.face], undefined);
            byFace[hit.face] = hit;
            mask |= 1 << hit.face;
            assert.equal(hit.body, 0);
            assert.equal(hit.effectiveRadius, 0.1);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12);
            // The scalar solver rounds each witness independently to f32.
            const gap = normal.reduce((s, n, i) => s + n * (pointB[i] - pointA[i]), 0);
            assert.ok(depth < 0 && Math.abs(depth - gap) < gapTolerance);
            assert.equal(hit.force.every(v => v === 0), step >= unloadSteps[hit.face]);
            const arm = pointB.map((v, i) => v - before.position[i]);
            inspect?.(step, arm, before.orientation);
            hit.force.forEach((f, i) => {
                const j = (i + 1) % 3, k = (i + 2) % 3;
                force[i] += f;
                torque[i] += arm[j] * hit.force[k] - arm[k] * hit.force[j];
            });
        }
        if (step === 0) first = hits[0];
        assert.equal(group.step(dt, [settings], [false]), hits.length);
        active += hits.length;
        assert.equal(world.time, (step + 1) * dt);
        assert.equal(shell.time, world.time);
        const body = world.state(0);
        near(momentum(shell, nodes), p.map((v, i) => v - dt * force[i]));
        near(body.velocity, before.velocity.map((v, i) => v + dt * force[i]));
        near(body.angularVelocity, before.angularVelocity.map((v, i) => v + dt * torque[i] / inertia));
        let column = 2;
        function compare(vector) {
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= tolerance,
                    `step ${step}, column ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (let i = 0; i < nodes; i++) {
            const n = shell.node(i);
            compare(n.position);
            compare(n.velocity);
        }
        compare(body.position);
        compare(body.velocity);
        compare(body.angularVelocity);
        compare(body.orientation);
        if (pairedPanel) assert.equal(mask, row[column++]);
        for (const hit of byFace) {
            compare(hit?.force ?? [0, 0, 0]);
            compare(hit?.pointB ?? [0, 0, 0]);
        }
        assert.equal(column, row.length);
    }
    assert.equal(active, total);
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
