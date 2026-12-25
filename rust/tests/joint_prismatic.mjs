// Inclined slider from utest_JOINT_prismatic.cpp, including the signed GetReaction2 wrench.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-prismatic.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005, g = 9.80665, h = Math.SQRT1_2, weight = g * h;
function close(actual, expected, tolerance) {
    assert.equal(actual.length, expected.length);
    const error = Math.hypot(...actual.map((value, i) => value - expected[i]));
    assert.ok(error < tolerance, `${actual} vs ${expected} (error ${error})`);
}

let row = 0;
for (const scene of [0, 1]) {
    const global = (x, y, z) => scene ? [z, x, y] : [x, y, z];
    function local(v) {
        const [x, y, z] = scene ? [v[1], v[2], v[0]] : v;
        return [x, h * (y - z), h * (y + z)];
    }
    const world = await createSystem(module, global(0, 0, -g));
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-6 });
    const guide = world.addBody({ fixed: true });
    if (scene) world.setOrientation(guide, [.5, .5, .5, .5]);
    const slider = world.addBody({ position: global(3, 2, 3), mass: 1 });
    const c = Math.cos(Math.PI / 8), s = Math.sin(Math.PI / 8);
    const a = (c + s) / 2, b = (c - s) / 2;
    world.setOrientation(slider, scene ? [a, b, b, a] : [c, -s, 0, 0]);
    world.setInertia(slider, [.04, .1, .1]);
    const anchor = global(1, 2, 3);
    const joint = world.addPrismatic(guide, slider, anchor, global(0, h, h));
    assert.equal(joint, 0);
    assert.throws(() => world.prismaticReaction(joint), RangeError);
    for (let step = 1; step <= 1000; step++) {
        world.step(dt);
        const state = world.state(slider);
        const offset = local(world.pointToWorld(slider, [-2, 0, 0]).map((x, i) => x - anchor[i]));
        const travel = -weight * dt * dt * step * (step + 1) / 2;
        close(offset, [0, 0, travel], 1e-11);
        const reaction = world.prismaticReaction(joint);
        const force = local(reaction.force), torque = local(reaction.torque);
        close(force, [0, weight, 0], 1e-7);
        close(torque, [-travel * weight, 0, 2 * weight], 2e-7);
        if (step !== 1 && step % 20 !== 0) continue;
        const r = rows[row++];
        assert.equal(r.length, 22);
        assert.deepEqual(r.slice(0, 2), [scene, step]);
        assert.ok(Math.abs(r[2] - world.time) < 1e-14);
        close(state.position, r.slice(3, 6), 1.1e-9);
        close(state.orientation, r.slice(6, 10), 1e-12);
        close(offset, r.slice(13, 16), 1.1e-9);
        // C++ iterates the offset translation and rotation rows separately,
        // leaving this transverse residual after 300 sweeps on the first step.
        const deficit = step === 1 ? weight * (40 / 41) ** 300 : 0;
        const dv = global(0, h * dt * deficit, -h * dt * deficit);
        close(state.velocity, dv.map((v, i) => r[10 + i] - v), 1e-10);
        close(force, [r[16], r[17] + deficit, r[18]], 1e-7);
        close(torque, [r[19] - travel * deficit, r[20], r[21] + 2 * deficit], 2e-7);
    }
    assert.throws(() => world.prismaticReaction(joint + 1), RangeError);
    const last = world.prismaticReaction(joint);
    assert.throws(() => world.step(0), RangeError);
    assert.deepEqual(world.prismaticReaction(joint), last);
    world.restore(world.checkpoint());
    assert.throws(() => world.prismaticReaction(joint), RangeError);
    world.step(dt);
    close(world.prismaticReaction(joint).force, last.force, 1e-7);
}
assert.equal(row, rows.length);

// ChLinkLockRevolutePrismatic: of a free motion only the slide along Z and the turn about X are left, as in
// `revolute_prismatic_projects_velocity_and_replays` of joints/slide.rs.
{
    const world = await createSystem(module, [0, 0, 0]);
    const guide = world.addBody({ fixed: true }), slider = world.addBody({ mass: 1 });
    world.setInertia(slider, [1, 1, 1]);
    for (const [slide, hinge] of [[[0, 0, 1], [0, 0, 1]], [[0, 0, 0], [1, 0, 0]], [[0, 0, NaN], [1, 0, 0]]])
        assert.throws(() => world.addRevolutePrismatic(guide, slider, [0, 0, 0], slide, hinge));
    assert.throws(() => world.addRevolutePrismatic(guide, guide, [0, 0, 0], [0, 0, 1], [1, 0, 0]));
    world.addRevolutePrismatic(guide, slider, [0, 0, 0], [0, 0, -2], [3, 0, 0]);
    world.setVelocity(slider, [1, 2, 3]);
    world.setAngularVelocity(slider, [4, 5, 6]);
    for (let step = 0; step < 100; step++) world.step(0.001);
    const state = world.state(slider);
    close(state.velocity, [0, 0, 3], 1e-9);
    close(state.angularVelocity, [4, 0, 0], 1e-9);
    close(state.position, [0, 0, 0.3], 1e-9);
}
