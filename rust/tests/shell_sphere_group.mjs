// Two independent shell meshes coupled to one rigid sphere.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellSphereGroup } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32, inertia = 0.025;
const base = [[-1, -1, 0], [1, -1, 0], [0, 1, 0]];
const upper = [[-1, -1, 0.5], [0, 1, 0.5], [1, -1, 0.5]];
const tip = [[-0.375, -0.25, d], [-0.625, -0.25, d + 0.5], [-0.375, -0.5, d + 0.5]];
const smc = { model: "hooke", useMaterialProperties: false };
const material = {
    sweepRadius: d, friction: 0.5,
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const options = [{ ...material, smc }, material], flags = [false, false];

function panel(mesh, points) {
    mesh.addTriangle(points.map(p => mesh.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

async function scene(second) {
    const group = await createShellSphereGroup(module, second ? 2 : 1);
    const { world, shells } = group;
    panel(shells[0], base);
    if (second) panel(shells[1], second);
    world.setSmc(smc);
    const id = world.addBody({ mass: 1, radius: 0.25, position: [0, 0, 0.25] });
    world.setInertia(id, [inertia, inertia, inertia]);
    world.setVelocity(id, [0.25, 0, -0.125]);
    world.setMaterial(id, { friction: material.friction });
    world.setSmcMaterial(id, material.coefficients);
    return group;
}

function snapshot({ shells, world }, counts = [3, 3]) {
    return {
        rigid: world.checkpoint(),
        meshes: shells.map((m, i) => ({
            time: m.time, nodes: Array.from({ length: counts[i] }, (_, j) => m.node(j)),
        })),
    };
}

function momentum(mesh) {
    const p = [0, 0, 0];
    for (let i = 0; i < 3; i++) {
        const node = mesh.node(i);
        node.velocity.forEach((v, j) => p[j] += node.mass * v);
    }
    return p;
}

function near(actual, expected) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, actual + " vs " + expected));
}

// In the mixed fixture the tip belongs to the same mesh in C++. Splitting it
// into a separate mesh must preserve its reaction against the base.
async function replay(mixed, scalar) {
    const group = await scene(mixed ? tip : upper);
    const { world, shells } = group;
    if (scalar) {
        world.setMeshContactMode("scalar");
        for (const shell of shells) shell.setScalarContacts(true);
    }
    const file = mixed ? "./shell-mixed.csv" : "./shell-sphere-group.csv";
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let total = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, 54);
        assert.equal(row[0], step);
        const before = shells.map(momentum), body = world.state(0);
        const reactions = [[0, 0, 0], [0, 0, 0]], torque = [0, 0, 0];
        let count = 0, mask = 0;
        for (const i of [0, 1]) {
            const hits = group.sphereContacts(i, dt, options[0]);
            assert.ok(hits.length <= 1);
            if (mixed && i === 1) assert.equal(hits.length, 0);
            for (const hit of hits) {
                assert.equal(hit.face, 0);
                assert.equal(hit.body, 0);
                assert.equal(hit.effectiveRadius, 0.1);
                reactions[i] = hit.force;
                mask |= 1 << i;
                count++;
                const arm = hit.pointB.map((v, j) => v - body.position[j]);
                for (let j = 0; j < 3; j++) {
                    const k = (j + 1) % 3, l = (j + 2) % 3;
                    torque[j] += arm[k] * hit.force[l] - arm[l] * hit.force[k];
                }
            }
        }
        const cross = group.contacts(dt, options, flags);
        assert.ok(cross.length <= Number(mixed));
        const tipForce = cross[0]?.force ?? [0, 0, 0];
        if (cross.length) {
            assert.deepEqual(cross[0].meshes, [0, 1]);
            assert.deepEqual(cross[0].faces, [0, 0]);
            mask |= 2;
            count++;
        }
        if (step === 0) {
            near(reactions[0], [-1.125, 0, 4.125]);
            if (mixed) near(tipForce, [0, 0, 4]);
            else near(reactions[1], [-1.125, 0, -3.875]);
        }
        assert.equal(mask, row[53], `step ${step}`);
        assert.equal(count, row[1], `step ${step}`);
        assert.equal(group.step(dt, options, flags), count);
        total += count;
        assert.equal(world.time, (step + 1) * dt);
        const ball = world.state(0);
        near(ball.velocity, body.velocity.map((v, i) => v + dt * (reactions[0][i] + reactions[1][i])));
        near(ball.angularVelocity, body.angularVelocity.map((v, i) => v + dt * torque[i] / inertia));
        let column = 2;
        function compare(vector, geometricTolerance) {
            const tolerance = scalar ? 1e-11 : geometricTolerance;
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= tolerance,
                    `${file} scalar=${scalar}, step ${step}, column ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (const [i, mesh] of shells.entries()) {
            assert.equal(mesh.time, world.time);
            near(momentum(mesh), before[i].map((v, j) =>
                v + dt * ((i ? tipForce[j] : -tipForce[j]) - reactions[i][j])));
            for (let j = 0; j < 3; j++) {
                const node = mesh.node(j);
                compare(node.position, 1e-8);
                compare(node.velocity, 1e-7);
            }
        }
        compare(ball.position, 1e-8);
        compare(ball.velocity, 1e-7);
        compare(ball.angularVelocity, 1e-7);
        compare(reactions[0], 1e-5);
        if (mixed) compare(tipForce, 1e-5);
        else compare(reactions[1], 1.5e-5);
    }
    assert.equal(total, mixed ? 232 : 512);
}
for (const mixed of [false, true]) {
    await replay(mixed, false);
    await replay(mixed, true);
}

for (const blockTip of [true, false]) {
    const group = await scene(tip);
    const { shells, world } = group;
    shells[0].setCollisionFilter(1, blockTip ? 1 << 15 : 0xffff);
    shells[1].setCollisionFilter(2);
    world.setCollisionFilter(0, 15, blockTip ? 0xffff : 0xfffd);
    const before = world.state(0).velocity;
    assert.equal(group.contacts(dt, options, flags).length, Number(!blockTip));
    assert.equal(group.sphereContacts(0, dt, options[0]).length, Number(blockTip));
    assert.equal(group.step(dt, options, flags), 1);
    const tipForce = blockTip ? [0, 0, 0] : [0, 0, 4];
    const ballForce = blockTip ? [-1.125, 0, 4.125] : [0, 0, 0];
    near(momentum(shells[0]), tipForce.map((f, i) => -dt * (f + ballForce[i])));
    near(momentum(shells[1]), tipForce.map(f => dt * f));
    near(world.state(0).velocity, before.map((v, i) => v + dt * ballForce[i]));
}

for (const enabled of [false, true]) {
    const group = await scene();
    panel(group.shells[0], tip);
    assert.equal(group.contacts(dt, [options[0]], [enabled]).length, Number(enabled));
    assert.equal(group.step(dt, [options[0]], [enabled]), 1 + Number(enabled));
}

{
    const group = await scene(upper);
    group.shells[0].setLoad(0, [1, 0, 0]);
    group.shells[1].addNode([0, 0, 1]);
    group.world.applyForce(0, [0, 1, 0]);
    const before = snapshot(group, [3, 4]);
    assert.throws(() => group.step(dt, options, flags), RangeError);
    assert.deepEqual(snapshot(group, [3, 4]), before);
}

{
    const group = await scene(upper);
    const before = snapshot(group);
    for (const i of [-1, 2, 0.5, "0"]) {
        assert.throws(() => group.sphereContacts(i, dt, options[0]), RangeError);
    }
    assert.throws(() => group.step(dt, options, [true]), RangeError);
    assert.throws(() => group.step(dt, [options[0], options[0]], flags), RangeError);
    assert.throws(() => group.step(0, options, flags), RangeError);
    assert.deepEqual(snapshot(group), before);
    group.world.step(dt);
    const advanced = snapshot(group);
    assert.throws(() => group.sphereContacts(1, dt, options[0]), RangeError);
    assert.throws(() => group.step(dt, options, flags), RangeError);
    assert.deepEqual(snapshot(group), advanced);
}
