// ChLinkLockPulley through Wasm: the table of joint_lock_pulley.rs. Tolerances are the ones of the
// native replay: pose and velocity 3e-11 (rounding of the belt constraint divided by the step),
// multipliers and loads 3e-11 * 2 kg / 5e-4 s plus 1e-11 relative.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-lock-pulley.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005, g = -9.80665;
const add = (a, b) => a.map((v, i) => v + b[i]);
const qrot = ([w, ...u], v) => {
    const c1 = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    const c2 = [u[1] * c1[2] - u[2] * c1[1], u[2] * c1[0] - u[0] * c1[2], u[0] * c1[1] - u[1] * c1[0]];
    return v.map((e, i) => e + 2 * (w * c1[i] + c2[i]));
};
const about = (x, y, z, angle) => {
    const n = Math.hypot(x, y, z), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), x * s, y * s, z * s];
};
const id = [1, 0, 0, 0], zero = [0, 0, 0];
const scenes = [
    { q: [about(1, 0, 0, 0.05), about(1, 0, 0, 0.05)], x: [zero, [1.0, 0.1, 0.05]],
      shaft: [[0.02, 0, 0.01], [0, -0.03, 0]], shaftRot: [id, id], radius: [0.3, 0.2], fixedSecond: false,
      v: [[0.1, 0, 0], [0, 0.05, 0]], w: [[0, 0, 2], [0, 0, -1]] },
    { q: [id, about(0, 1, 0, 0.4)], x: [zero, [0.9, 0.2, 0.1]], shaft: [zero, [0.01, 0, 0.02]],
      shaftRot: [id, id], radius: [0.25, 0.4], fixedSecond: true,
      v: [[0, 0, 0.1], zero], w: [[0.1, 0.2, 1.5], zero] },
    { q: [about(1, 2, 3, 0.7), about(0, 1, 1, -0.5)], x: [[0.1, 0, 0.2], [0.8, -0.4, 0.3]],
      shaft: [[0, 0.02, 0], [0.03, 0, 0]], shaftRot: [about(1, 0, 0, 0.3), about(0, 1, 0, -0.2)],
      radius: [0.3, 0.3], fixedSecond: false,
      v: [[0, 0.1, 0], [0.05, 0, 0]], w: [[0.5, 0, 1], [0, 0.3, -0.5]] },
];
const tolerance = (i, expected) => i < 2 ? 0 : i <= 28 ? 3e-11 : 3e-11 * 2 / dt + 1e-11 * Math.abs(expected);
let row = 0, worst = 0, worstLoad = 0;
for (const [scene, s] of scenes.entries()) {
    const world = await createSystem(module, [0, 0, g]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const first = world.addBody({ mass: 2, position: s.x[0] });
    const second = world.addBody({ mass: 1, position: s.x[1], fixed: s.fixedSecond });
    for (const [i, body] of [first, second].entries()) {
        world.setOrientation(body, s.q[i]);
        world.setInertia(body, i === 0 ? [0.15, 0.15, 0.15] : [0.08, 0.08, 0.08]);
    }
    const point = i => add(s.x[i], qrot(s.q[i], s.shaft[i]));
    const axis = i => qrot(s.q[i], qrot(s.shaftRot[i], [0, 0, 1]));
    const definition = { pointA: point(0), axisA: axis(0), pointB: point(1), axisB: axis(1),
        radiusA: s.radius[0], radiusB: s.radius[1] };
    assert.throws(() => world.addPulley(first, first, definition), RangeError);
    assert.throws(() => world.addPulley(first, second, { ...definition, radiusA: 0 }), RangeError);
    assert.throws(() => world.addPulley(first, second, { ...definition, axisB: zero, axisA: zero }), RangeError);
    assert.equal(world.addPulley(first, second, definition), 0);
    assert.throws(() => world.linkMultipliers(0), RangeError);
    world.setVelocity(first, s.v[0]);
    world.setAngularVelocity(first, s.w[0]);
    if (!s.fixedSecond) {
        world.setVelocity(second, s.v[1]);
        world.setAngularVelocity(second, s.w[1]);
    }
    let replay;
    for (let step = 1; step <= 300; step++) {
        const incoming = [first, second].map(body => world.state(body).orientation);
        world.step(dt);
        const multipliers = world.linkMultipliers(0);
        assert.equal(multipliers.length, 1);
        const loads = world.linkReactions(0);
        if (step === 150) {
            replay = await createSystem(module);
            replay.restore(world.checkpoint());
            assert.throws(() => replay.linkMultipliers(0), RangeError);
        } else if (replay) {
            replay.step(dt);
            assert.deepEqual(replay.state(first), world.state(first));
            assert.deepEqual(replay.linkMultipliers(0), multipliers);
            assert.deepEqual(replay.linkReactions(0), loads);
        }
        if (step !== 1 && step % 6 !== 0) continue;
        const values = [scene, step, world.time];
        for (const body of [first, second]) {
            const { position, orientation, velocity, angularVelocity } = world.state(body);
            values.push(...position, ...orientation, ...velocity, ...angularVelocity);
        }
        values.push(...multipliers);
        loads.forEach(({ force, centerTorque }, i) => {
            if (i === 1 && s.fixedSecond) values.push(0, 0, 0, 0, 0, 0);
            else values.push(...force, ...qrot([incoming[i][0], ...incoming[i].slice(1).map(v => -v)], centerTorque));
        });
        const expected = rows[row++];
        assert.equal(values.length, expected.length);
        const bad = [];
        values.forEach((v, i) => {
            if (i >= 2 && i <= 28) worst = Math.max(worst, Math.abs(v - expected[i]));
            if (i > 28) worstLoad = Math.max(worstLoad, Math.abs(v - expected[i]));
            if (!(Math.abs(v - expected[i]) <= tolerance(i, expected[i]))) bad.push(`field ${i}: ${v} vs ${expected[i]}`);
        });
        assert.equal(bad.length, 0, `scene ${scene}, step ${step}: ${bad.join("; ")}`);
    }
}
assert.equal(row, rows.length);
if (process.env.REPORT_ERRORS) console.error(`joint_lock_pulley wasm worst error: state ${worst.toExponential()}, loads ${worstLoad.toExponential()}`);
