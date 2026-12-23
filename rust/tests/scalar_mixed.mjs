// Replay the Bullet rows from src/tests/rust/nsc-mixed.sh. The fast sphere
// tests BB's best iterate at the iteration limit as well as converged steps.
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
const csv = await readFile(new URL("./scalar-mixed.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1).map(line => line.split(","));
const restored = await createSystem(module);
const subtract = (a, b) => a.map((x, i) => x - b[i]);
const cross = ([x, y, z], [u, v, w]) => [y * w - z * v, z * u - x * w, x * v - y * u];

let at = 0;
for (const name of ["stick", "stress"]) {
    const stick = name === "stick";
    const world = await createSystem(module, stick ? [0.05, -0.025, -10] : [0, 0, -10]);
    world.setMeshContactMode("scalar");
    world.setNsc({ friction: 0.5, restitution: 0, recovery: 0, maxRecoverySpeed: 0 });
    world.setJointSolver("bb-contact");
    const floor = addSharp(world, { fixed: true, box: [4, 4, 0.25], position: [0, 0, -0.125] });
    world.setMeshBoxMargin(floor, 0.01);
    const ball = addSharp(world, { mass: 2, position: [0, 0, 0.499], radius: 0.5 });
    world.setInertia(ball, [0.2, 0.2, 0.2]);
    world.setVelocity(ball, stick ? [-0.002, 0.001, 0] : [1, 0, 0]);
    world.setAngularVelocity(ball, stick ? [0.005, 0.01, 0.00001] : [0, 2, 0.5]);
    for (const id of [floor, ball]) world.setContactResistance(id, { rolling: 1 / 64, spinning: 1 / 128 });

    let exhausted = 0;
    for (let step = 1; step <= 100; step++) {
        const [scenario, mode, ...fields] = rows[at++];
        const [index, count, gap, iterations, residual, ...expected] = fields.map(Number);
        const key = `${name} step ${step}`;
        assert.deepEqual([scenario, mode, index, count], [name, "bullet", step, 1], key);
        const hits = world.contacts();
        assert.equal(hits.length, count, key);
        const [hit] = hits;
        assert.deepEqual([hit.a, hit.b, hit.depth], [floor, ball, gap], key);
        const arm = subtract(hit.pointB, world.state(ball).position);
        if (stick) world.applyTorque(ball, [0, 0, 0.05]);
        restored.restore(world.checkpoint());
        assert.deepEqual(restored.contacts(), hits, key);
        world.step(0.001);
        restored.step(0.001);
        assert.deepEqual(restored.checkpoint(), world.checkpoint(), key);

        const stats = world.contactSolveStats();
        assert.deepEqual(restored.contactSolveStats(), stats, key);
        assert.equal(stats.iterations, iterations, key);
        assert.equal(stats.converged, residual <= 1e-11, key);
        assert.ok(Math.abs(stats.relativeResidual - residual) <= 1e-14, key);
        if (!stats.converged) {
            assert.equal(iterations, 300, key);
            exhausted++;
        }
        const { position, velocity, angularVelocity } = world.state(ball);
        const load = world.contactLoad(ball);
        assert.deepEqual(restored.contactLoad(ball), load, key);
        const { force, torque } = load;
        // The recorded couple excludes the moment about the sphere center.
        const couple = subtract(torque, cross(arm, force));
        const actual = [
            ["position", position, 0], ["velocity", velocity, 0],
            ["angular velocity", angularVelocity, 0], ["force", force, 0],
            ["torque", torque, 0], ["couple", couple, 1e-12],
        ];
        assert.equal(expected.length, 18, key);
        actual.forEach(([field, vector, tolerance], i) => {
            vector.forEach((v, j) => {
                const target = expected[3 * i + j];
                assert.ok(Math.abs(v - target) <= tolerance, `${key}, ${field}[${j}]: ${v} vs ${target}`);
            });
        });
    }
    assert.equal(exhausted, stick ? 0 : 94);
}
assert.equal(at, rows.length);
