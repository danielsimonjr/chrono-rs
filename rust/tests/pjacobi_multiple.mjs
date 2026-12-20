// Sphere against a floor and wall. References from src/tests/rust/pjacobi-multiple.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 512;
const defaults = { maxIterations: 50, omega: 0.2, sharpness: 1, tolerance: 0 };
const custom = { maxIterations: 12, omega: 0.4, sharpness: 0.75, tolerance: 0.001 };
const cross = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x];

async function replayFixture(file, { settings, slidingOnly, apgd = false, first = false } = {}) {
    const gravity = [0, -10, -10];
    const world = await createSystem(module, gravity);
    const { maxIterations, tolerance } = settings ?? defaults;
    const statsFor = system => apgd ? system.apgdSolveStats() : system.jacobiSolveStats();
    world.setJointSolver(apgd ? "apgd" : "pjacobi");
    world.setMeshContactMode("scalar");
    if (settings) world.setJacobiSettings(settings);
    world.setNsc({ friction: 0.5, restitution: 0, recovery: 0, maxRecoverySpeed: 0 });
    const support = (u, v) => world.addBody({ fixed: true, mesh: {
        vertices: [[0, 0, 0], u, v], triangles: [[0, 1, 2]], sweepRadius: 1 / 32,
    } });
    const sphere = () => world.addBody({ mass: 2, radius: 0.25, position: [0.5, 0.2734375, 0.2734375] });
    let ball = first ? sphere() : undefined;
    const floor = support([2, 0, 0], [0, 2, 0]);
    const wall = support([0, 0, 2], [2, 0, 0]);
    ball ??= sphere();
    world.setInertia(ball, [0.05, 0.05, 0.05]);
    world.setVelocity(ball, [0.5, 0, 0]);
    world.setAngularVelocity(ball, [0, 1, -1]);
    const ids = [floor, wall, ball];
    for (const [name, id] of Object.entries({ floor, wall, ball })) {
        if (name !== slidingOnly) world.setContactResistance(id, { rolling: 1 / 64, spinning: 1 / 128 });
    }
    // Chrono places a sliding-only contact's three rows before a six-row contact.
    const order = first || slidingOnly === "floor" ? [floor, wall] : [wall, floor];

    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const lines = csv.trim().split("\n").slice(1);
    assert.equal(lines.length, 128);
    let replay;
    for (const [step, line] of lines.entries()) {
        const row = line.split(",").map(Number);
        assert.equal(row.length, apgd ? 35 : 36);
        assert.equal(row[0], step);
        if (step === 1 || step === 64) {
            const saved = world.checkpoint();
            replay = await createSystem(module);
            replay.restore(saved);
            assert.deepEqual(replay.jacobiSettings(), settings ?? defaults);
            assert.deepEqual(replay.apgdSettings(), { maxIterations: 50, tolerance: 0 });
            assert.equal(statsFor(replay), null);
            assert.deepEqual(replay.checkpoint(), saved);
        }
        const before = world.state(ball);
        const hits = world.contacts();
        assert.equal(hits.length, row[1]);
        assert.deepEqual(hits.map(({ a, b }) => [a, b]), order.map(id => [id, ball]));
        world.step(dt);
        const stats = statsFor(world);
        assert.equal(stats.iterations, row[2]);
        // The early-exit fixture reaches tolerance on sweep six at step
        // 104, then on the first sweep of all 23 remaining steps.
        const expected = tolerance === 0.9 && step >= 104 ? (step === 104 ? 6 : 1) : maxIterations;
        assert.equal(stats.iterations, expected);
        if (apgd) {
            assert.equal(stats.converged, false);
            assert.equal(world.jacobiSolveStats(), null);
        } else {
            assert.equal(stats.maxViolation < tolerance, expected < maxIterations);
        }
        // CSV loads are in floor, wall, sphere order even when the sphere is body 0.
        const loads = [];
        for (const id of ids) loads[id] = world.contactLoad(id);
        if (replay) {
            replay.step(dt);
            assert.deepEqual(replay.checkpoint(), world.checkpoint());
            assert.deepEqual(statsFor(replay), stats);
            for (const id of ids) assert.deepEqual(replay.contactLoad(id), loads[id]);
        }

        // Resolve the direct couple at each support before summing the
        // moments about the sphere center used to assemble the solver rows.
        const moment = [0, 0, 0];
        for (const { a, pointA, pointB } of hits) {
            const { force, torque } = loads[a];
            const armTorque = cross(pointA, force);
            const couple = torque.map((x, i) => x - armTorque[i]);
            if (slidingOnly) {
                if (a === order[0]) assert.ok(Math.hypot(...couple) < 1e-10);
                else if (!apgd || Math.hypot(...force) > 0) assert.ok(Math.hypot(...couple) > 0);
            }
            const opposite = cross(pointB.map((x, i) => x - before.position[i]), force);
            for (let i = 0; i < 3; i++) moment[i] -= opposite[i] + couple[i];
        }
        for (let i = 0; i < 3; i++) {
            assert.ok(Math.abs(loads[floor].force[i] + loads[wall].force[i] + loads[ball].force[i]) < 1e-10);
            assert.ok(Math.abs(moment[i] - loads[ball].torque[i]) < 1e-10);
        }

        const { position, orientation, velocity, angularVelocity } = world.state(ball);
        if (apgd) {
            // APGD applies both the linear and angular parts of its best iterate.
            const { force, torque } = loads[ball];
            for (let i = 0; i < 3; i++) {
                const dv = velocity[i] - before.velocity[i] - dt * gravity[i];
                const dw = angularVelocity[i] - before.angularVelocity[i];
                assert.ok(Math.abs(2 * dv - dt * force[i]) < 1e-12);
                assert.ok(Math.abs(0.05 * dw - dt * torque[i]) < 1e-12);
            }
        } else if (slidingOnly) {
            // Angular projection can still change the reported impulse along
            // the second normal after the linear increment has been applied.
            const { normal, pointB } = hits[1];
            const { force, torque } = loads[ball];
            const excess = force.map((f, i) => f * dt - 2 * (velocity[i] - before.velocity[i] - dt * gravity[i]));
            const along = excess.reduce((sum, x, i) => sum + x * normal[i], 0);
            const correction = cross(pointB.map((x, i) => x - before.position[i]), excess);
            assert.ok(along > 0);
            for (let i = 0; i < 3; i++) {
                assert.ok(Math.abs(excess[i] - along * normal[i]) < 1e-10);
                const angular = 0.05 * (angularVelocity[i] - before.angularVelocity[i]);
                assert.ok(Math.abs(angular - dt * torque[i] + correction[i]) < 1e-10);
            }
        }
        const actual = [
            ...(apgd ? [stats.residual] : [stats.maxViolation, stats.maxDelta]),
            ...position, ...orientation, ...velocity, ...angularVelocity,
            ...ids.flatMap(id => [...loads[id].force, ...loads[id].torque])];
        assert.equal(actual.length, row.length - 3);
        actual.forEach((x, i) => assert.ok(Math.abs(x - row[i + 3]) < 1e-10,
            `${file} step ${step} field ${i + 3}, ${x} vs ${row[i + 3]}`));
    }
}

await replayFixture("./pjacobi-multiple.csv");
await replayFixture("./pjacobi-custom.csv", { settings: custom });
await replayFixture("./pjacobi-early.csv", { settings: { ...custom, tolerance: 0.9 } });
await replayFixture("./pjacobi-mixed.csv", { slidingOnly: "floor" });
await replayFixture("./pjacobi-mixed-wall.csv", { slidingOnly: "wall" });
await replayFixture("./apgd-multiple.csv", { apgd: true });
await replayFixture("./apgd-mixed.csv", { apgd: true, slidingOnly: "floor" });
await replayFixture("./apgd-mixed-wall.csv", { apgd: true, slidingOnly: "wall" });
await replayFixture("./apgd-first.csv", { apgd: true, first: true });
