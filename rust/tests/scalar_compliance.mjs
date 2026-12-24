// Bullet scenarios from src/tests/rust/nsc-compliance.sh. The separate
// "exact" callback replaces Bullet witnesses and is excluded from the CSV.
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
const world = await createSystem(module);
const replay = await createSystem(module);
const csv = await readFile(new URL("./scalar-compliance.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1);
const dt = 1 / 512, depth = 20 / 16384;
const a = { normal: 1 / 65536, tangential: 0.000022, rolling: 0.00004, spinning: 0.000036, damping: 1 / 32 };
const b = { normal: 3 / 65536, tangential: 0.000051, rolling: 0.0000215, spinning: 0.0000177, damping: 1 / 64 };
const hard = [{ ...a, normal: 0 }, { ...b, normal: 0 }];
const v = [1 / 64, -1 / 128, 0], w = [1 / 64, -1 / 128, 1 / 64];
const scenes = {
    settle: { steps: 200, depth: depth / 2 },
    equilibrium: { surfaces: [b, a] },
    single: { depth: depth / 4, surfaces: [a, null] },
    clamp: { depth: 1 / 64 },
    tangential: { v, friction: 0.5 },
    sliding: { v: [0.5, -0.25, 0], friction: 0.5, surfaces: [b, a] },
    angular: { w, resistance: 0.125 },
    "hard-normal": { v, friction: 0.5, surfaces: hard },
    "angular-only": { w, resistance: 0.125, surfaces: hard },
    "low-speed": { v: [0, 0, -0.125], restitution: 0.5 },
    bounce: { v: [0.01, 0, -2], w, friction: 0.5, resistance: 0.125, restitution: 0.5 },
    stress: { v: [0.5, -0.375, 0], friction: 0.5, surfaces: [b, a] },
};

let at = 0;
for (const [name, scene] of Object.entries(scenes)) {
    const { friction = 0, restitution = 0, resistance = 0, surfaces = [a, b] } = scene;
    world.reset([0, 0, -10]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction, restitution, recovery: 1, maxRecoverySpeed: 0.6, bounceThreshold: 0.1 });
    const floor = addSharp(world, { fixed: true, box: [4, 4, 0.25], position: [0, 0, -0.125] });
    world.setMeshBoxMargin(floor, Math.fround(0.01));
    const ball = addSharp(world, { mass: 2, radius: 0.5, position: [0, 0, 0.5 - (scene.depth ?? depth)] });
    world.setInertia(ball, [0.2, 0.2, 0.2]);
    if (scene.v) world.setVelocity(ball, scene.v);
    if (scene.w) world.setAngularVelocity(ball, scene.w);
    for (const [side, id] of [floor, ball].entries()) {
        world.setContactResistance(id, { rolling: resistance, spinning: resistance });
        if (surfaces[side]) world.setContactCompliance(id, surfaces[side]);
    }
    for (let step = 1; step <= (scene.steps ?? 1); step++) {
        const [scenario, ...fields] = rows[at++].split(",");
        const [index, gap, iterations, residual] = fields.map(Number);
        const key = `${name} step ${step}`;
        assert.deepEqual([scenario, index], [name, step], key);
        const hits = world.contacts();
        assert.equal(hits.length, 1, key);
        const [hit] = hits;
        assert.deepEqual([hit.a, hit.b, hit.depth], [floor, ball, gap], key);
        const center = world.state(ball).position;
        replay.restore(world.checkpoint());
        assert.deepEqual(replay.contacts(), hits, key);
        world.step(dt);
        replay.step(dt);
        assert.deepEqual(replay.checkpoint(), world.checkpoint(), key);

        const stats = world.contactSolveStats();
        assert.deepEqual(replay.contactSolveStats(), stats, key);
        assert.equal(stats.iterations, iterations, key);
        assert.equal(stats.converged, name !== "stress", key);
        assert.equal(stats.relativeResidual, residual, key);
        const { position, velocity, angularVelocity } = world.state(ball);
        const load = world.contactLoad(ball);
        assert.deepEqual(replay.contactLoad(ball), load, key);
        const { force, torque } = load;
        // Remove the moment of the contact force at the measured sphere witness.
        const [x, y, z] = hit.pointB.map((p, i) => p - center[i]);
        const [fx, fy, fz] = force;
        const moment = [y * fz - z * fy, z * fx - x * fz, x * fy - y * fx];
        const couple = torque.map((t, i) => t - moment[i]);
        const actual = [...position, ...velocity, ...angularVelocity, ...force, ...torque, ...couple];
        const expected = fields.slice(11).map(Number);
        assert.equal(actual.length, expected.length);
        // Only the reconstructed couple can lose a bit in the subtraction.
        actual.forEach((value, i) => assert.ok(i < 15 ? value === expected[i] : Math.abs(value - expected[i]) < 1e-15,
            `${key}, component ${i}: ${value} vs ${expected[i]}`));
    }
}
assert.equal(at, rows.length);
