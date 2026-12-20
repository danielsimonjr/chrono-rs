// Two spinning triangle meshes drop onto a third. See src/tests/rust/pjacobi-stack.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 256;

async function run(solver, custom) {
    const file = `./${solver}-stack${custom ? "-custom" : ""}.csv`;
    const settings = custom ?? { maxIterations: 50, tolerance: 0 };
    const world = await createSystem(module, [0, 0, 0]);
    const apgd = solver === "apgd";
    const diagnostics = system => apgd ? system.apgdSolveStats() : system.jacobiSolveStats();
    const checkSettings = system => {
        assert.deepEqual(system.apgdSettings(), settings);
        assert.deepEqual(system.jacobiSettings(), { maxIterations: 50, tolerance: 0, omega: 0.2, sharpness: 1 });
    };
    if (custom) world.setApgdSettings(settings);
    world.setJointSolver(solver);
    checkSettings(world);
    world.setMeshContactMode("scalar");
    world.setNsc({ friction: 0.5, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const triangle = vertices => ({ vertices, triangles: [[0, 1, 2]], sweepRadius: 1 / 32 });
    const floor = world.addBody({ fixed: true, mesh: triangle([[-1, -0.5, 0], [1, -0.5, 0], [0, 1, 0]]) });
    const middle = world.addBody({ mass: 2, position: [0, 0, 0.09375],
        mesh: triangle([[-0.5, -0.25, 0], [0.5, -0.25, 0], [0, 0.5, 0]]) });
    const top = world.addBody({ mass: 2, position: [0, 0, 0.1875],
        mesh: triangle([[-0.25, -0.125, 0], [0, 0.25, 0], [0.25, -0.125, 0]]) });
    const movers = [middle, top];
    const ids = [floor, ...movers];
    for (const id of movers) world.setInertia(id, [1, 1, 1]);
    world.setVelocity(middle, [0, 0, -0.375]);
    world.setVelocity(top, [0, 0, -0.75]);
    world.setAngularVelocity(middle, [0, 0, 0.5]);
    world.setAngularVelocity(top, [0, 0, -0.5]);

    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const lines = csv.trim().split("\n").slice(1);
    assert.equal(lines.length, 64);
    assert.equal(diagnostics(world), null);
    const lowerContacts = custom ? [3, 3, 3, 3, 3] : [3, apgd ? 3 : 2];
    let replay;
    for (const [step, line] of lines.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, apgd ? 48 : 49);
        assert.equal(row[0], step);
        // Restore both on approach and immediately after the simultaneous impact.
        if (step === 22 || step === 23) {
            const saved = world.checkpoint();
            replay = await createSystem(module);
            replay.restore(saved);
            assert.equal(replay.meshContactMode(), "scalar");
            checkSettings(replay);
            assert.equal(diagnostics(replay), null);
            assert.deepEqual(replay.checkpoint(), saved);
        }
        const before = movers.map(id => world.state(id));
        const hits = world.contacts();
        assert.equal(hits.length, row[1]);
        // APGD makes a second upper interface impact. With early stopping,
        // the custom run still has both interfaces active at that point.
        const upperCount = step === 22 || (apgd && step === 24) ? 3 : 0;
        const lowerCount = lowerContacts[step - 22] ?? 0;
        assert.deepEqual(hits.map(({ a, b }) => [a, b]), [
            ...Array(upperCount).fill([top, middle]),
            ...Array(lowerCount).fill([middle, floor]),
        ]);
        world.step(dt);
        const stats = diagnostics(world);
        assert.ok(stats, `missing ${solver} diagnostics at step ${step}`);
        assert.equal(stats.iterations, row[2]);
        assert.equal(world.contactSolveStats(), null);
        if (apgd) {
            assert.equal(world.jacobiSolveStats(), null);
            assert.equal(stats.converged, !hits.length || row[3] < settings.tolerance);
            assert.equal(stats.converged, stats.iterations < settings.maxIterations);
            if (!hits.length) assert.deepEqual(stats, { iterations: 0, residual: 0, converged: true });
        } else {
            assert.equal(world.apgdSolveStats(), null);
            assert.equal(stats.iterations, 50);
        }
        const loads = ids.map(id => world.contactLoad(id));
        if (replay) {
            replay.step(dt);
            assert.deepEqual(diagnostics(replay), stats);
            assert.deepEqual(ids.map(id => replay.contactLoad(id)), loads);
            assert.deepEqual(replay.checkpoint(), world.checkpoint());
        }

        const states = movers.map(id => world.state(id));
        const actual = [
            ...(apgd ? [stats.residual] : [stats.maxViolation, stats.maxDelta]),
            ...states.flatMap(({ position, orientation, velocity, angularVelocity }) =>
                [...position, ...orientation, ...velocity, ...angularVelocity]),
            ...loads.flatMap(({ force, torque }) => [...force, ...torque])];
        assert.equal(actual.length, row.length - 3);
        actual.forEach((x, i) => assert.ok(Math.abs(x - row[i + 3]) < 1e-10,
            `${file} step ${step} field ${i + 3}, ${x} vs ${row[i + 3]}`));

        // Both movers have mass 2 and unit inertia. Only contacts change momentum.
        for (let i = 0; i < 3; i++) {
            assert.ok(Math.abs(loads.reduce((sum, load) => sum + load.force[i], 0)) < 1e-10);
            for (const [k, id] of movers.entries()) {
                const dv = states[k].velocity[i] - before[k].velocity[i];
                const dw = states[k].angularVelocity[i] - before[k].angularVelocity[i];
                assert.ok(Math.abs(2 * dv - dt * loads[id].force[i]) < 1e-12);
                assert.ok(Math.abs(dw - dt * loads[id].torque[i]) < 1e-12);
            }
        }
    }
}

await run("pjacobi");
await run("apgd");
await run("apgd", { maxIterations: 20, tolerance: 1.5 });
