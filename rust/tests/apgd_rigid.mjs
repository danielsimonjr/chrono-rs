// Sliding sphere on a swept triangle from src/tests/rust/apgd-rigid.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope unless a case sets one.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    return id;
}

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 512, gravity = [0, 0, -10], sweepRadius = 1 / 32;
const mass = 2, inertia = 0.05, radius = 0.25;
const resistance = { rolling: 1 / 64, spinning: 1 / 128 };

async function replay(file, resistant) {
    // Checkpoint serialization excludes the historical APGD search flag.
    function stepReference(system) {
        system.setCompiledQuirks({ apgdSearch: true });
        system.step(dt);
        system.setCompiledQuirks({});
    }
    const world = await createSystem(module, gravity);
    world.setJointSolver("apgd");
    world.setMeshContactMode("scalar");
    world.setNsc({ friction: 0.5, restitution: 0, recovery: 0, maxRecoverySpeed: 0 });
    const floor = addSharp(world, { fixed: true, mesh: {
        vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0]], triangles: [[0, 1, 2]], sweepRadius,
    } });
    const ball = addSharp(world, { mass, radius, position: [0.5, 0.5, radius + sweepRadius - 1 / 128] });
    world.setInertia(ball, [inertia, inertia, inertia]);
    world.setVelocity(ball, [0.5, 0, 0]);
    if (resistant) {
        for (const id of [floor, ball]) world.setContactResistance(id, resistance);
        world.setAngularVelocity(ball, [0, 1, 0.5]);
    }
    assert.equal(world.apgdSolveStats(), null);

    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const lines = csv.trim().split("\n").slice(1);
    assert.equal(lines.length, 128);
    let restart;
    for (const [step, line] of lines.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, 33);
        assert.equal(row[0], step);
        if (step === 1 || step === 64) {
            const bytes = world.checkpoint();
            restart = await createSystem(module);
            restart.restore(bytes);
            assert.equal(restart.apgdSolveStats(), null);
            assert.equal(restart.meshContactMode(), "scalar");
            assert.deepEqual(restart.checkpoint(), bytes);
        }

        // Chrono reports witnesses from the incoming pose but velocities,
        // reactions and best projected residual from the completed solve.
        const before = world.state(ball);
        const hits = world.contacts();
        assert.equal(hits.length, row[1]);
        assert.equal(hits.length, 1);
        const [{ a, b, depth, pointA, pointB, normal }] = hits;
        assert.deepEqual([a, b], [floor, ball]);
        stepReference(world);
        const stats = world.apgdSolveStats();
        assert.equal(stats.iterations, 50);
        assert.equal(stats.iterations, row[2]);
        assert.equal(stats.converged, false);
        assert.ok(stats.residual >= 0);
        assert.equal(world.jacobiSolveStats(), null);
        assert.equal(world.contactSolveStats(), null);
        const { force, torque } = world.contactLoad(ball);
        const support = world.contactLoad(floor);
        const { position, orientation, velocity, angularVelocity } = world.state(ball);
        const actual = [stats.residual, depth, ...pointA, ...pointB, ...normal,
            ...position, ...orientation, ...velocity, ...angularVelocity, ...force, ...torque];
        actual.forEach((value, i) => assert.ok(Math.abs(value - row[i + 3]) < 1e-10,
            `${file} step ${step} field ${i + 3}, ${value} vs ${row[i + 3]}`));

        // APGD uses the final projected multipliers for both reported
        // loads and body motion, including any angular resistance.
        for (let i = 0; i < 3; i++) {
            assert.ok(Math.abs(force[i] + support.force[i]) < 1e-10);
            const change = mass * (velocity[i] - before.velocity[i] - dt * gravity[i]);
            const spin = inertia * (angularVelocity[i] - before.angularVelocity[i]);
            assert.ok(Math.abs(change - dt * force[i]) < 1e-12);
            assert.ok(Math.abs(spin - dt * torque[i]) < 1e-12);
        }
        if (restart) {
            stepReference(restart);
            assert.deepEqual(restart.apgdSolveStats(), stats);
            assert.deepEqual(restart.contactLoad(ball), { force, torque });
            assert.deepEqual(restart.checkpoint(), world.checkpoint());
        }
    }

    const saved = world.checkpoint();
    const stats = world.apgdSolveStats();
    assert.throws(() => world.step(0), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
    assert.deepEqual(world.apgdSolveStats(), stats);
    world.setJointSolver("psor");
    world.step(dt);
    assert.equal(world.apgdSolveStats(), null);
}

await replay("./apgd-rigid.csv", false);
await replay("./apgd-rigid-resistance.csv", true);
