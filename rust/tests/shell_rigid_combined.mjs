// Simultaneous rigid mesh and sphere contact against a deformable shell.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellRigidGroup, createShellSphereGroup } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32, inertia = 0.025;
const velocity = [0.25, 0, -0.125];
const smc = { model: "hooke", useMaterialProperties: false };
const surface = {
    sweepRadius: d, friction: 0.5,
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const settings = { ...surface, smc };

async function scene(count, withMesh = true, factory = createShellRigidGroup) {
    const group = await factory(module, count);
    const { world, shells } = group;
    // The last panel receives both reactions. Any other panel is far away.
    for (const [i, mesh] of shells.entries()) {
        const x = i === count - 1 ? 0 : 4;
        const points = [[x - 1, -1, 0], [x + 1, -1, 0], [x, 1, 0]];
        mesh.addTriangle(points.map(p => mesh.addNode(p)),
            { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
    }
    world.setSmc(smc);
    function addBody(shape) {
        const id = world.addBody({ mass: 1, ...shape });
        world.setInertia(id, [inertia, inertia, inertia]);
        world.setVelocity(id, velocity);
        world.setSmcMaterial(id, surface.coefficients);
        world.setMaterial(id, { friction: surface.friction });
    }
    if (withMesh) {
        const vertices = [[0.125, 0.125, -0.25], [-0.125, 0.125, 0.25], [0.125, -0.125, 0.25]];
        addBody({ position: [-0.5, -0.375, 0.25 + d], mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius: d } });
    }
    addBody({ position: [0.375, -0.25, 0.25], radius: 0.25 });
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
        const { velocity, mass } = mesh.node(i);
        velocity.forEach((v, j) => p[j] += mass * v);
    }
    return p;
}

function near(actual, expected) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, actual + " vs " + expected));
}

const csv = await readFile(new URL("./shell-rigid-combined.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 256);
async function replay(count, scalar) {
    const group = await scene(count);
    const { shells, world } = group;
    if (scalar) world.setMeshContactMode("scalar");
    const active = count - 1, shell = shells[active];
    const options = [settings, surface].slice(0, count), flags = Array(count).fill(false);
    for (const [step, row] of rows.entries()) {
        assert.equal(row.length, 53);
        assert.equal(row[0], step);
        const p = momentum(shell), before = [world.state(0), world.state(1)];
        assert.deepEqual(group.contacts(dt, options, flags), []);
        if (count === 2) {
            assert.deepEqual(group.rigidMeshContacts(0, dt, settings), []);
            assert.deepEqual(group.sphereContacts(0, dt, settings), []);
        }
        const rigid = group.rigidMeshContacts(active, dt, settings);
        const spheres = group.sphereContacts(active, dt, settings);
        assert.ok(rigid.length <= 1 && spheres.length <= 1);
        assert.equal(rigid.length | (spheres.length << 1), row[52], `step ${step}`);
        const forces = [[0, 0, 0], [0, 0, 0]], torques = [[0, 0, 0], [0, 0, 0]];
        for (const [i, hits] of [rigid, spheres].entries()) {
            for (const hit of hits) {
                assert.equal(hit.body, i);
                if (i === 0) assert.deepEqual(hit.faces, [0, 0]);
                else assert.equal(hit.face, 0);
                forces[i] = hit.force;
                const arm = hit.pointB.map((v, j) => v - before[i].position[j]);
                for (let j = 0; j < 3; j++) {
                    const k = (j + 1) % 3, l = (j + 2) % 3;
                    torques[i][j] = arm[k] * hit.force[l] - arm[l] * hit.force[k];
                }
            }
        }
        if (step === 0) {
            for (const f of forces) near(f, [-1.125, 0, 4.125]);
            near(torques[0], [0.515625, -0.19921875, 0.140625]);
            near(torques[1], [0, 0.28125, 0]);
        }
        assert.equal(rigid.length + spheres.length, row[1]);
        assert.equal(group.step(dt, options, flags), row[1]);
        assert.equal(world.time, (step + 1) * dt);
        for (const m of shells) assert.equal(m.time, world.time);
        if (count === 2) near(momentum(shells[0]), [0, 0, 0]);
        near(momentum(shell), p.map((v, i) => v - dt * (forces[0][i] + forces[1][i])));
        let column = 2;
        function compare(vector, geometric) {
            const tolerance = scalar ? 1e-11 : geometric;
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= tolerance,
                    `step ${step}, column ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (let i = 0; i < 3; i++) {
            const n = shell.node(i);
            compare(n.position, 1e-8);
            compare(n.velocity, 1e-7);
        }
        for (const i of [0, 1]) {
            const body = world.state(i);
            near(body.velocity, before[i].velocity.map((v, j) => v + dt * forces[i][j]));
            near(body.angularVelocity, before[i].angularVelocity.map((v, j) => v + dt * torques[i][j] / inertia));
            compare(body.position, 1e-8);
            compare(body.velocity, 1e-7);
            compare(body.angularVelocity, 2e-7);
            compare(body.orientation, 2e-8);
            compare(forces[i], 1e-5);
        }
        assert.equal(column, 52);
    }
}

for (const count of [1, 2]) {
    await replay(count, false);
    await replay(count, true);
}

{
    const group = await scene(1, false);
    const reference = await scene(1, false, createShellSphereGroup);
    for (let i = 0; i < 32; i++) {
        const n = reference.step(dt, [settings], [false]);
        assert.equal(group.step(dt, [settings], [false]), n);
        assert.deepEqual(snapshot(group), snapshot(reference));
    }
    const spheres = await scene(1, true, createShellSphereGroup);
    assert.equal(spheres.step(dt, [settings], [false]), 1);
    near(spheres.world.state(0).velocity, velocity);
    near(spheres.world.state(1).velocity, velocity.map((v, i) => v + dt * [-1.125, 0, 4.125][i]));
}

{
    const group = await scene(2);
    group.shells[1].addNode([0, 0, 1]);
    group.shells[0].setLoad(0, [0, 1, 0]);
    group.world.applyTorque(0, [1, 0, 0]);
    const before = snapshot(group, [3, 4]);
    for (const i of [-1, 2, 0.5, "1"]) {
        assert.throws(() => group.rigidMeshContacts(i, dt, settings), RangeError);
    }
    assert.throws(() => group.step(dt, [settings, surface], [false, false]), RangeError);
    assert.deepEqual(snapshot(group, [3, 4]), before);
}
