// Two spinning triangle meshes drop onto a third. See src/tests/rust/pjacobi-stack.sh.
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
const dt = 1 / 256;

const defaults = { maxIterations: 50, tolerance: 0 };
const jacobiDefaults = { ...defaults, omega: 0.2, sharpness: 1 };
const psorDefaults = { ...defaults, omega: 1, sharpness: 1 };

// Each impact entry counts [top-middle, middle-floor] contacts from step 22.
async function run(solver, impacts, custom) {
    const psor = solver === "chrono-psor";
    const apgd = solver === "apgd";
    const file = `./${psor ? "psor" : solver}-stack${custom ? "-custom" : ""}.csv`;
    // Checkpoint serialization excludes the historical APGD search flag.
    function stepReference(system) {
        if (apgd) system.setCompiledQuirks({ apgdSearch: true });
        system.step(dt);
        if (apgd) system.setCompiledQuirks({});
    }
    const world = await createSystem(module, [0, 0, 0]);
    const diagnostics = system => {
        const all = {
            "chrono-psor": system.chronoPsorSolveStats(),
            pjacobi: system.jacobiSolveStats(),
            apgd: system.apgdSolveStats(),
        };
        for (const [name, stats] of Object.entries(all)) {
            if (name !== solver) assert.equal(stats, null);
        }
        return all[solver];
    };
    const checkSettings = system => {
        assert.deepEqual(system.apgdSettings(), apgd && custom ? custom : defaults);
        assert.deepEqual(system.chronoPsorSettings(), psor && custom ? custom : psorDefaults);
        assert.deepEqual(system.jacobiSettings(), jacobiDefaults);
    };
    if (custom && apgd) world.setApgdSettings(custom);
    if (custom && psor) world.setChronoPsorSettings(custom);
    world.setJointSolver(solver);
    checkSettings(world);
    world.setMeshContactMode("scalar");
    world.setNsc({ friction: 0.5, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const triangle = vertices => ({ vertices, triangles: [[0, 1, 2]], sweepRadius: 1 / 32 });
    const floor = addSharp(world, { fixed: true, mesh: triangle([[-1, -0.5, 0], [1, -0.5, 0], [0, 1, 0]]) });
    const middle = addSharp(world, { mass: 2, position: [0, 0, 0.09375],
        mesh: triangle([[-0.5, -0.25, 0], [0.5, -0.25, 0], [0, 0.5, 0]]) });
    const top = addSharp(world, { mass: 2, position: [0, 0, 0.1875],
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
    const { tolerance, maxIterations } = custom ?? defaults;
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
        const [upperCount, lowerCount] = impacts[step - 22] ?? [0, 0];
        assert.deepEqual(hits.map(({ a, b }) => [a, b]), [
            ...Array(upperCount).fill([top, middle]),
            ...Array(lowerCount).fill([middle, floor]),
        ]);
        stepReference(world);
        const stats = diagnostics(world);
        assert.ok(stats, `missing ${solver} diagnostics at step ${step}`);
        assert.equal(stats.iterations, row[2]);
        assert.equal(world.contactSolveStats(), null);
        if (apgd) {
            assert.equal(stats.converged, !hits.length || row[3] < tolerance);
            assert.equal(stats.converged, stats.iterations < maxIterations);
            if (!hits.length) assert.deepEqual(stats, { iterations: 0, residual: 0, converged: true });
        } else if (!hits.length) {
            assert.deepEqual(stats, { iterations: tolerance > 0 ? 1 : maxIterations, maxViolation: 0, maxDelta: 0 });
        } else if (tolerance === 0) {
            assert.equal(stats.iterations, maxIterations);
        } else {
            assert.ok(stats.iterations < maxIterations && stats.maxViolation < tolerance);
        }
        const loads = ids.map(id => world.contactLoad(id));
        if (psor && step !== 22) {
            // The surviving floor contacts at step 23 are already separating.
            for (const { force, torque } of loads) assert.ok([...force, ...torque].every(x => x === 0));
        }
        if (replay) {
            stepReference(replay);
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

await run("pjacobi", [[3, 3], [0, 2]]);
await run("apgd", [[3, 3], [0, 3], [3, 0]]);
await run("apgd", [[3, 3], [0, 3], [3, 3], [0, 3], [0, 3]], { maxIterations: 20, tolerance: 1.5 });
await run("chrono-psor", [[3, 3], [0, 3]]);
await run("chrono-psor", [[3, 3], [0, 1]], { maxIterations: 20, tolerance: 0.01, omega: 0.875, sharpness: 0.75 });
