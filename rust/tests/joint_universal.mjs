// ChLinkUniversal pendulums from utest_JOINT_universal.cpp plus an offset pendulum.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-universal.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005, gravity = [0, 0, -9.80665];
const dot = (a, b) => a.reduce((sum, value, i) => sum + value * b[i], 0);
let row = 0;
for (const scene of [0, 1, 2]) {
    const world = await createSystem(module, gravity);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const ground = world.addBody({ fixed: true });
    const initial = [[0, 2, 0], [-2, 0, 0], [1.25, 2 + Math.SQRT2, 3 - Math.SQRT2]];
    const body = world.addBody({ mass: 1, position: initial[scene] });
    const half = scene === 2 ? Math.PI / 8 : Math.PI / 4;
    const c = Math.cos(half), s = Math.sin(half);
    world.setOrientation(body, scene === 1 ? [c, 0, s, 0] : [c, s, 0, 0]);
    const point = scene === 2 ? [1, 2, 3] : [0, 0, 0];
    const arm = [scene === 2 ? 0.25 : 0, 0, -2];
    world.setInertia(body, [0.1, 0.1, 0.04]);
    const x = world.directionToWorld(body, [1, 0, 0]);
    const axisB = () => world.directionToWorld(body, [0, 1, 0]);
    assert.throws(() => world.addUniversal(ground, body, point, x, x), RangeError);
    const joint = world.addUniversal(ground, body, point, x, axisB());
    assert.equal(joint, 0);
    assert.throws(() => world.universalReaction(joint), RangeError);
    let replay;
    for (let step = 1; step <= 1000; step++) {
        const incoming = world.state(body).velocity;
        world.step(dt);
        const { position, orientation, velocity, angularVelocity } = world.state(body);
        const { force, torque } = world.universalReaction(joint);
        const y = axisB();
        const offset = world.pointToWorld(body, arm.map(v => -v)).map((v, i) => v - point[i]);
        assert.ok(Math.hypot(...offset) < 1.4e-6);
        assert.ok(Math.abs(dot(x, y)) < 5e-8);
        assert.ok(Math.abs(dot(torque, x)) < 1e-12 && Math.abs(dot(torque, y)) < 1e-12);
        for (let i = 0; i < 3; i++) {
            assert.ok(Math.abs(force[i] + (velocity[i] - incoming[i]) / dt - gravity[i]) < 1e-9);
        }
        if (step === 500) {
            replay = await createSystem(module);
            replay.restore(world.checkpoint());
            assert.throws(() => replay.universalReaction(joint), RangeError);
        } else if (replay) {
            replay.step(dt);
            assert.deepEqual(replay.state(body), world.state(body));
            assert.deepEqual(replay.universalReaction(joint), { force, torque });
        }
        if (step !== 1 && step % 20 !== 0) continue;
        const values = [scene, step, world.time, ...position, ...orientation, ...velocity,
            ...angularVelocity, ...offset, dot(x, y), ...force, ...torque];
        const expected = rows[row++];
        assert.equal(values.length, expected.length);
        values.forEach((v, i) => {
            const tolerance = i < 2 ? 0 : i >= 23 ? 1e-9 : i >= 20 ? 2e-8
                : i >= 10 && i <= 15 ? 1e-10 : 1e-12;
            assert.ok(Math.abs(v - expected[i]) <= tolerance,
                `scene ${scene}, step ${step}, field ${i}: ${v} vs ${expected[i]}`);
        });
    }
    assert.throws(() => world.prismaticReaction(joint), RangeError);
    assert.throws(() => world.universalReaction(joint + 1), RangeError);
    const last = world.universalReaction(joint);
    // A quarter turn about local -Z aligns B's Y with A's X, making the row singular.
    const q = scene === 1 ? [c, -s, s, -c] : [c, s, s, -c];
    world.setOrientation(body, q.map(v => v * Math.SQRT1_2));
    assert.throws(() => world.step(dt), RangeError);
    assert.deepEqual(world.universalReaction(joint), last);
}
assert.equal(row, rows.length);
