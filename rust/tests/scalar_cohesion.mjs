// Single independent sphere-box steps from src/tests/rust/nsc-cohesion.sh.
// Include contacts across a positive gap and BB's best iterate on exhaustion.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const world = await createSystem(module);
const replay = await createSystem(module);
const csv = await readFile(new URL("./scalar-cohesion.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1);
assert.equal(rows.length, 166);

for (const row of rows) {
    const [name, ...fields] = row.split(",");
    const [dt, friction, cohesion, speed, slip, count, combined, rhs, jz, fz, jx, vz, vx, wy,
        iterations, residual, converged, depth, envelope, rolling, spinning] = fields.map(Number);
    world.reset([0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction, restitution: 0, recovery: 0, maxRecoverySpeed: 0 });
    const floor = world.addBody({ fixed: true, box: [4, 4, 0.25], position: [0, 0, -0.125] });
    world.setMeshBoxMargin(floor, Math.fround(0.01));
    const ball = world.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.5 - depth] });
    world.setInertia(ball, [0.2, 0.2, 0.2]);
    world.setVelocity(ball, [slip, 0, speed]);
    if (name !== "one-sided") world.setCohesionImpulse(floor, 2 * cohesion);
    world.setCohesionImpulse(ball, cohesion);
    for (const id of [floor, ball]) {
        world.setContactResistance(id, { rolling, spinning });
        world.setCollisionEnvelope(id, envelope);
    }
    const hits = world.contacts();
    assert.equal(hits.length, count, row);
    if (count) {
        assert.equal(hits[0].depth > 0, depth < 0, row);
        assert.equal(combined, Math.fround(Math.min(world.cohesionImpulse(floor), world.cohesionImpulse(ball))), row);
    }
    assert.equal(rhs, 0, row);
    replay.restore(world.checkpoint());
    assert.deepEqual(replay.contacts(), hits, row);
    world.step(dt);
    replay.step(dt);
    assert.deepEqual(replay.checkpoint(), world.checkpoint(), row);
    const { force } = world.contactLoad(ball);
    const reaction = world.contactLoad(floor).force;
    assert.ok(force.every((f, i) => f === -reaction[i]), row);
    assert.ok(force[2] === fz && dt * force[0] === jx, row);
    // Jz is recorded before conversion to force and can differ on rescaling.
    assert.ok(Math.abs(dt * force[2] - jz) < 1e-14, row);
    const { velocity, angularVelocity } = world.state(ball);
    assert.ok(velocity.every((v, i) => v === [vx, 0, vz][i]), row);
    assert.ok(angularVelocity.every((v, i) => v === [0, wy, 0][i]), row);
    const stats = world.contactSolveStats();
    assert.deepEqual(replay.contactSolveStats(), stats, row);
    // The C++ logger writes zero when no constraints exist. The API counts
    // BB's single empty-gradient check even on a free-flight step.
    assert.equal(stats.iterations, count ? iterations : 1, row);
    assert.equal(stats.converged, Boolean(converged), row);
    assert.ok(Math.abs(stats.relativeResidual - residual) < 1e-14, row);
}
