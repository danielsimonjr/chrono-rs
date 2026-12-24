// A swept rigid triangle slides and rotates against a deformable BST shell.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellRigidMeshSystem } from "../web/chrono.mjs";
import { pairedPanel, replay } from "./common/shell_primitive.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, d = 1 / 32, inertia = 0.025;
// Bullet rounds each scalar witness independently to f32.
const gapLimit = mode => mode === "scalar" ? 3e-9 : 1e-12;
const base = [[-1, -1, 0], [1, -1, 0], [0, 1, 0]];
const tip = [[0.125, 0.125, -0.25], [-0.125, 0.125, 0.25], [0.125, -0.125, 0.25]];
const options = {
    sweepRadius: d, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};

function panel(mesh, vertices) {
    mesh.addTriangle(vertices.map(p => mesh.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

async function scene() {
    const system = await createShellRigidMeshSystem(module);
    const { shell, world } = system;
    panel(shell, base);
    world.setSmc(options.smc);
    const id = world.addBody({
        mass: 1, position: [-0.5, -0.375, 0.25 + d], inertia: [inertia, inertia, inertia],
        mesh: { vertices: tip, triangles: [[0, 1, 2]], sweepRadius: d },
    });
    world.setVelocity(id, [0.25, 0, -0.125]);
    world.setMaterial(id, { friction: options.friction });
    world.setSmcMaterial(id, options.coefficients);
    return system;
}

function momentum(mesh, first = 0) {
    const p = [0, 0, 0];
    for (let i = first; i < first + 3; i++) {
        const { velocity, mass } = mesh.node(i);
        velocity.forEach((v, j) => p[j] += mass * v);
    }
    return p;
}

function near(actual, expected) {
    assert.equal(actual.length, 3);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, actual + " vs " + expected));
}

function snapshot({ shell, world }, count = 3) {
    const nodes = Array.from({ length: count }, (_, id) => shell.node(id));
    return { time: shell.time, nodes, rigid: world.checkpoint() };
}

for (const mode of ["auto", "scalar"]) {
    const system = await scene();
    const { shell, world } = system;
    world.setMeshContactMode(mode);
    const csv = await readFile(new URL("./shell-rigid-mesh.csv", import.meta.url), "utf8");
    const rows = csv.trim().split("\n");
    assert.equal(rows.length, 256);
    let active = 0;
    for (const [step, line] of rows.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, 36);
        assert.equal(row[0], step);
        const p = momentum(shell), before = world.state(0);
        const hits = system.contacts(dt, options);
        assert.equal(hits.length, row[1], `step ${step}`);
        const force = [0, 0, 0], torque = [0, 0, 0];
        for (const hit of hits) {
            const { pointA, pointB, normal, depth } = hit;
            assert.equal(hit.body, 0);
            assert.deepEqual(hit.faces, [0, 0]);
            assert.equal(hit.effectiveRadius, 0.1);
            assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-12);
            const gap = normal.reduce((s, n, i) => s + n * (pointB[i] - pointA[i]), 0);
            assert.ok(depth < 0 && Math.abs(depth - gap) < gapLimit(mode));
            const arm = pointB.map((v, i) => v - before.position[i]);
            hit.force.forEach((f, i) => {
                const j = (i + 1) % 3, k = (i + 2) % 3;
                force[i] += f;
                torque[i] += arm[j] * hit.force[k] - arm[k] * hit.force[j];
            });
        }
        if (step === 0) {
            near(hits[0].pointA, [-0.375, -0.25, d]);
            near(hits[0].pointB, [-0.375, -0.25, 0]);
            near(hits[0].normal, [0, 0, 1]);
            assert.equal(hits[0].depth, -d);
            near(force, [-1.125, 0, 4.125]);
            near(torque, [0.515625, -0.19921875, 0.140625]);
        }
        assert.equal(system.step(dt, options), hits.length);
        active += hits.length;
        assert.equal(shell.time, (step + 1) * dt);
        assert.equal(world.time, shell.time);
        const body = world.state(0);
        near(momentum(shell), p.map((v, i) => v - dt * force[i]));
        near(body.velocity, before.velocity.map((v, i) => v + dt * force[i]));
        near(body.angularVelocity, before.angularVelocity.map((v, i) => v + dt * torque[i] / inertia));
        let column = 2;
        function compare(vector, geometricTolerance) {
            const tolerance = mode === "scalar" ? 1e-11 : geometricTolerance;
            for (const value of vector) {
                assert.ok(Math.abs(value - row[column]) <= tolerance,
                    `step ${step}, column ${column}, ${value} vs ${row[column]}`);
                column++;
            }
        }
        for (let i = 0; i < 3; i++) {
            const node = shell.node(i);
            compare(node.position, 1e-8);
            compare(node.velocity, 1e-7);
        }
        compare(body.position, 1e-8);
        compare(body.velocity, 1e-7);
        compare(body.angularVelocity, 2e-7);
        compare(body.orientation, 1e-8);
        compare(force, 1e-5);
        assert.equal(column, row.length);
    }
    assert.equal(active, 130);
}

{
    // The rigid faces are in the opposite order to the shell faces.
    const system = await createShellRigidMeshSystem(module);
    const { shell, world } = system;
    const shift = ([x, y, z]) => [x + 4, y, z];
    panel(shell, base);
    panel(shell, base.map(shift));
    world.setSmc(options.smc);
    world.addBody({ fixed: true });
    const id = world.addBody({
        fixed: true, position: [-0.5, -0.375, 0.25 + d],
        mesh: { vertices: [...tip.map(shift), ...tip], triangles: [[0, 1, 2], [3, 4, 5]], sweepRadius: d },
    });
    world.setSmcMaterial(id, options.coefficients);
    const hits = system.contacts(dt, options).sort((a, b) => a.faces[0] - b.faces[0]);
    assert.deepEqual(hits.map(hit => hit.faces), [[0, 1], [1, 0]]);
    for (const hit of hits) {
        assert.equal(hit.body, 1);
        near(hit.force, [0, 0, 4]);
        near(hit.pointB, [-0.375 + 4 * hit.faces[0], -0.25, 0]);
    }
    assert.equal(system.step(dt, options), 2);
    for (const first of [0, 3]) near(momentum(shell, first), [0, 0, -4 * dt]);
}

{
    const system = await scene();
    const { shell, world } = system;
    // The sphere also overlaps the shell but only the rigid mesh participates.
    world.addBody({ radius: 0.25, position: [0.375, -0.25, 0.25] });
    shell.setCollisionFilter(1, 0x7fff);
    world.setCollisionFilter(0, 15);
    assert.deepEqual(system.contacts(dt, options), []);
    shell.setCollisionFilter(1);
    world.setCollisionFilter(0, 15, 0xfffd);
    const before = world.state(0);
    assert.equal(system.step(dt, options), 0);
    near(world.state(0).velocity, before.velocity);
    world.setCollisionFilter(0, 15, 1 << 1);
    assert.equal(system.contacts(dt, options).length, 1);
    world.setReferenceToCom(0, { position: [0, 0, 1] });
    assert.deepEqual(system.contacts(dt, options), []);
}

for (const enabled of [false, true]) {
    const system = await scene();
    panel(system.shell, [[0.375, -0.25, d], [0.625, -0.25, d + 0.5], [0.375, 0, d + 0.5]]);
    assert.equal(system.shell.selfContacts(dt, options).length, 1);
    assert.equal(system.step(dt, options, enabled), 1 + Number(enabled));
    near(momentum(system.shell, 3), [0, 0, enabled ? 4 * dt : 0]);
}

{
    const system = await scene();
    system.shell.addNode([0, 0, 1]);
    system.shell.setLoad(1, [1, 0, 0]);
    system.world.applyForce(0, [0, 1, 0]);
    const before = snapshot(system, 4);
    assert.equal(system.contacts(dt, options).length, 1);
    assert.deepEqual(snapshot(system, 4), before);
    assert.throws(() => system.step(dt, options, true), RangeError);
    assert.deepEqual(snapshot(system, 4), before);
}

{
    const system = await scene();
    const before = snapshot(system);
    assert.throws(() => system.step(dt, options, 1), RangeError);
    assert.throws(() => system.step(0, options), RangeError);
    assert.throws(() => system.contacts(dt, { ...options, sweepRadius: 0 }), RangeError);
    assert.deepEqual(snapshot(system), before);
    system.world.step(dt);
    const advanced = snapshot(system);
    assert.throws(() => system.contacts(dt, options), RangeError);
    assert.throws(() => system.step(dt, options), RangeError);
    assert.deepEqual(snapshot(system), advanced);
}

// Two tips of one rigid body load opposite sides of a shell seam. Reordering
// the rigid faces must change only the second index in each reported pair.
async function replaySeam(mode, reverse) {
    const first = tip.map(([x, y, z]) => [x + 0.125, y - 0.375, z]);
    const vertices = [...first, ...first.map(([x, y, z]) => [-x, -y, z])];
    const triangles = [[0, 1, 2], [3, 4, 5]];
    if (reverse) triangles.reverse();
    const tips = {
        create(world) {
            world.setMeshContactMode(mode);
            return world.addBody({ mass: 1, position: [0, 0, 0.25 + d],
                mesh: { vertices, triangles, sweepRadius: d } });
        },
        contacts(group, ...args) {
            return group.rigidMeshContacts(...args).map(hit => {
                const [face, rigid] = hit.faces;
                assert.equal(rigid, reverse ? 1 - face : face);
                if (group.world.time === 0) {
                    const x = face === 0 ? 0.25 : -0.25;
                    near(hit.pointA, [x, -x, d]);
                    near(hit.pointB, [x, -x, 0]);
                    near(hit.force, [-1.125, 0, 4.125]);
                }
                return { ...hit, face };
            });
        },
    };
    await replay(tips, new URL("./shell-mesh-seam.csv", import.meta.url), [[115, 101]], 232, {
        pairedPanel, gapTolerance: gapLimit(mode),
        // The geometric mesh path uses f64 witnesses, while Bullet rounds to f32.
        tolerance: mode === "scalar" ? 1e-11 :
            { state: 1e-8, velocity: 1e-7, spin: 3e-7, force: 1e-5, witness: 1e-7 },
    });
}

for (const mode of ["auto", "scalar"]) {
    await replaySeam(mode, false);
    await replaySeam(mode, true);
}

// The low tip of each body contacts one shell face. The upright second
// triangles collide with each other above the seam, including at restart.
const impact = {
    create(world, x) {
        const s = Math.sign(x);
        const upright = s < 0
            ? [[0, -0.25, 0], [0, 0.25, 0], [0, 0, 0.375]]
            : [[0, -0.0625, 0.0625], [0, 0, 0.1875], [0, 0.0625, 0.0625]];
        const vertices = [
            [s * 0.25, -s * 0.25, -0.25], [s * 0.125, -s * 0.25, 0.25], [s * 0.25, -s * 0.5, 0.25],
            ...upright,
        ];
        return world.addBody({ mass: 1, position: [x, 0, 0.25 + d],
            mesh: { vertices, triangles: [[0, 1, 2], [3, 4, 5]], sweepRadius: d } });
    },
    contacts(group, ...args) {
        return group.rigidMeshContacts(...args).map(hit => {
            assert.deepEqual(hit.faces, [1 - hit.body, 0]);
            return { ...hit, face: hit.faces[0] };
        });
    },
};
await replay(impact, new URL("./shell-mesh-impact.csv", import.meta.url), [[0, 135], [153, 0]], 304, {
    pairedPanel, rigidHits: 290, gapTolerance: gapLimit("scalar"), tolerance: 1e-11,
    bodies: [-1, 1].map(s => ({ x: s * 5 / 128, speed: [-s * 0.25, 0, -0.125] })),
});
