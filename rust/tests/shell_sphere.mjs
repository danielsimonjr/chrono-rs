// Coupled sliding sphere and swept BST triangle from shell-sphere.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellSphereSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, sweepRadius = 1 / 32, radius = 0.25, inertia = 0.025;
const options = {
    sweepRadius, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};

async function scene(seam = false) {
    const system = await createShellSphereSystem(module);
    const { shell, world } = system;
    const points = seam
        ? [[-1, -1, 0], [1, -1, 0], [-1, 1, 0], [1, 1, 0]]
        : [[-1, -1, 0], [1, -1, 0], [0, 1, 0]];
    if (seam) shell.setBendingModel("chrono");
    for (const point of points) shell.addNode(point);
    for (const ids of seam ? [[0, 1, 2], [1, 3, 2]] : [[0, 1, 2]]) {
        shell.addTriangle(ids, { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
    }
    world.setSmc(options.smc);
    const id = world.addBody({ mass: 1, radius, position: [0, 0, radius] });
    assert.equal(id, 0);
    world.setInertia(id, [inertia, inertia, inertia]);
    world.setVelocity(id, [0.25, 0, -0.125]);
    world.setMaterial(id, { friction: options.friction });
    world.setSmcMaterial(id, options.coefficients);
    return system;
}

function snapshot({ world, shell }, count = 3) {
    const nodes = Array.from({ length: count }, (_, i) => shell.node(i));
    return { time: shell.time, nodes, rigid: world.checkpoint() };
}

function momentum(shell, count) {
    const total = [0, 0, 0];
    for (let i = 0; i < count; i++) {
        const { velocity, mass } = shell.node(i);
        velocity.forEach((v, j) => total[j] += mass * v);
    }
    return total;
}

function near(actual, expected) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, actual + " vs " + expected));
}

for (const seam of [false, true]) {
    const count = seam ? 4 : 3;
    const system = await scene(seam);
    const { world, shell } = system;
    const csv = await readFile(new URL(seam ? "./shell-seam.csv" : "./shell-sphere.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let active = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, seam ? 42 : 29);
        assert.equal(row[0], step);
        const before = world.state(0), p = momentum(shell, count);
        const hits = system.contacts(dt, options);
        assert.equal(hits.length, row[1], `step ${step}`);
        const force = [0, 0, 0], torque = [0, 0, 0];
        const forces = [[0, 0, 0], [0, 0, 0]];
        let mask = 0;
        for (const hit of hits) {
            const { face, body, pointA, pointB, normal, depth, effectiveRadius } = hit;
            assert.ok(face === 0 || (seam && face === 1));
            assert.equal(mask & (1 << face), 0);
            mask |= 1 << face;
            forces[face] = hit.force;
            assert.equal(body, 0);
            assert.equal(effectiveRadius, 0.1);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12);
            const gap = normal.reduce((s, n, i) => s + n * (pointB[i] - pointA[i]), 0);
            assert.ok(depth < 0 && Math.abs(gap - depth) < 1e-12);
            const arm = pointB.map((v, i) => v - before.position[i]);
            hit.force.forEach((f, i) => {
                const j = (i + 1) % 3, k = (i + 2) % 3;
                force[i] += f;
                torque[i] += arm[j] * hit.force[k] - arm[k] * hit.force[j];
            });
        }
        if (step === 0) {
            near(hits[0].normal, [0, 0, 1]);
            assert.equal(hits[0].depth, -sweepRadius);
            near(hits[0].pointA, [0, 0, sweepRadius]);
            near(hits[0].pointB, [0, 0, 0]);
            near(force, [-1.125, 0, 4.125].map(v => v * hits.length));
            near(torque, [0, 0.28125 * hits.length, 0]);
        }
        assert.equal(system.step(dt, options), hits.length);
        active += hits.length;
        assert.equal(shell.time, (step + 1) * dt);
        assert.equal(world.time, shell.time);
        const sphere = world.state(0);
        near(momentum(shell, count), p.map((v, i) => v - dt * force[i]));
        near(sphere.velocity, before.velocity.map((v, i) => v + dt * force[i]));
        near(sphere.angularVelocity, before.angularVelocity.map((v, i) => v + dt * torque[i] / inertia));
        let column = 2;
        function compare(vector, tolerance) {
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= tolerance,
                    `step ${step}, field ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (let id = 0; id < count; id++) {
            const node = shell.node(id);
            compare(node.position, 1e-8);
            compare(node.velocity, 1e-7);
        }
        compare(sphere.position, 1e-8);
        compare(sphere.velocity, 1e-7);
        compare(sphere.angularVelocity, seam ? 2e-7 : 1e-7);
        if (seam) {
            for (const f of forces) compare(f, 1e-5);
            assert.equal(mask, row[41]);
        }
    }
    assert.equal(active, seam ? 231 : 168);
}

for (const [shellMask, sphereMask] of [[0x7fff, 0xffff], [0xffff, 0xfffd]]) {
    const system = await scene();
    const { world, shell } = system;
    shell.setCollisionFilter(1, shellMask);
    world.setCollisionFilter(0, 15, sphereMask);
    const before = world.state(0);
    assert.deepEqual(system.contacts(dt, options), []);
    assert.equal(system.step(dt, options), 0);
    near(momentum(shell, 3), [0, 0, 0]);
    near(world.state(0).velocity, before.velocity);
    shell.setCollisionFilter(1, 1 << 15);
    world.setCollisionFilter(0, 15, 1 << 1);
    assert.equal(system.contacts(dt, options).length, 1);
    const id = world.addBody({ radius, position: [-0.5, -0.5, radius] });
    world.setCollisionFilter(id, 15, 1 << 1);
    const hits = system.contacts(dt, options);
    assert.equal(hits.length, 2);
    assert.ok(hits.some(h => h.body === id && h.face === 0));
}

{
    const system = await scene();
    system.shell.addNode([0, 0, 1]);
    system.shell.setLoad(1, [1, 0, 0]);
    system.world.applyForce(0, [0, 1, 0]);
    const before = snapshot(system, 4);
    assert.equal(system.contacts(dt, options).length, 1);
    assert.deepEqual(snapshot(system, 4), before);
    assert.throws(() => system.step(dt, options), RangeError);
    assert.deepEqual(snapshot(system, 4), before);
}

{
    const system = await scene();
    function rejected(step, settings) {
        const before = snapshot(system);
        assert.throws(() => system.contacts(step, settings), RangeError);
        assert.throws(() => system.step(step, settings), RangeError);
        assert.deepEqual(snapshot(system), before);
    }
    rejected(0, options);
    rejected(dt, { ...options, sweepRadius: 0 });
    system.world.setSmc(null);
    rejected(dt, options);
    system.world.setSmc();
    rejected(dt, options);
    system.world.setSmc(options.smc);
    system.shell.step(dt);
    rejected(dt, options);
}
