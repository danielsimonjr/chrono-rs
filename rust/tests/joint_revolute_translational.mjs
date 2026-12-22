// ChLinkRevoluteTranslational through Wasm: the table of joint_revolute_translational.rs.
// Tolerances: pose and velocity 1e-11. A multiplier or load is mass * dv / dt, so its tolerance
// is the velocity tolerance times the largest mass over the step (3 kg / 5e-4 s), plus 1e-11 relative.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-revolute-translational.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005, g = -9.80665;
const add = (a, b) => a.map((v, i) => v + b[i]);
const scale = (a, s) => a.map(v => v * s);
const sub = (a, b) => a.map((v, i) => v - b[i]);
const qmul = ([aw, ax, ay, az], [bw, bx, by, bz]) => [
    aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw];
const qrot = (q, v) => {
    const [w, x, y, z] = q, [u, s] = [[x, y, z], w];
    const c1 = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    const c2 = [u[1] * c1[2] - u[2] * c1[1], u[2] * c1[0] - u[0] * c1[2], u[0] * c1[1] - u[1] * c1[0]];
    return v.map((e, i) => e + 2 * (s * c1[i] + c2[i]));
};
const axisAngle = (axis, angle) => {
    const n = Math.hypot(...axis), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s];
};
const unit = (v) => scale(v, 1 / Math.hypot(...v));
const scenes = [
    { frame: axisAngle([1, 0, 0], Math.PI / 2), point: [0.3, -0.2, 0.5], distance: 0.5, fixedFirst: true,
      offsets: [[0, 0, 0], [0.1, 0.2, -0.05]], v1: [0, 0, 0], w1: [0, 0, 0], v2: [0.2, 0, -1],
      w2: [0.5, 0.1, 0], errorPos: [0.01, -0.02, 0.015], errorRot: axisAngle([1, 0, 0], 0.01) },
    { frame: axisAngle(unit([1, 2, 3]), 0.7), point: [1, 2, 3], distance: 0.4, fixedFirst: false,
      offsets: [[0.05, -0.1, 0.2], [-0.1, 0.15, 0.1]], v1: [0.3, -0.2, 0.4], w1: [0.1, 0, -0.3],
      v2: [0.2, 0.1, 0], w2: [-0.1, 0.2, 0.3], errorPos: [0, 0, 0], errorRot: [1, 0, 0, 0] },
    { frame: axisAngle([0, 1, 0], -0.4), point: [0, 0, 0], distance: 0.5, fixedFirst: true,
      offsets: [[0, 0, 0], [0.2, 0.05, 0.1]], v1: [0, 0, 0], w1: [0, 0, 0], v2: [0, 0, 0],
      w2: [0, 0, 0], errorPos: [0.05, -0.04, 0.03], errorRot: axisAngle(unit([1, 1, 0]), 0.1) },
];
const tolerance = (i, expected) => i < 2 ? 0 : i <= 28 ? 1e-11 : 1e-11 * 3 / dt + 1e-11 * Math.abs(expected);
let row = 0, worst = 0, worstLoad = 0;
for (const [scene, s] of scenes.entries()) {
    const world = await createSystem(module, [0, 0, g]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const x = qrot(s.frame, [1, 0, 0]);
    const first = world.addBody({ mass: 3, position: add(s.point, qrot(s.frame, s.offsets[0])),
        fixed: s.fixedFirst });
    // Place body 2 at its disturbed start: the wrapper has no position setter.
    const start2 = add(add(add(s.point, scale(x, s.distance)), qrot(s.frame, s.offsets[1])), s.errorPos);
    const second = world.addBody({ mass: 1.5, position: start2 });
    world.setOrientation(first, s.frame);
    world.setInertia(first, [0.2, 0.2, 0.2]);
    world.setInertia(second, [0.1, 0.1, 0.1]);
    // The wrapper takes world geometry, so describe body 2 in its disturbed pose.
    const q2 = qmul(s.errorRot, s.frame);
    // The slider point lies at minus the body-centre offset in body 2's own axes.
    const local = s.offsets[1].map(v => -v);
    world.setOrientation(second, q2);
    const geometry = {
        pivot: s.point, axis: qrot(s.frame, [0, 0, 1]),
        point: add(start2, qrot(q2, local)), directionX: qrot(q2, [1, 0, 0]),
        directionY: qrot(q2, [0, 1, 0]), distance: s.distance,
    };
    assert.throws(() => world.addRevoluteTranslational(first, first, geometry), RangeError);
    assert.throws(() => world.addRevoluteTranslational(first, second, { ...geometry, axis: [0, 0, 0] }), RangeError);
    assert.throws(() => world.addRevoluteTranslational(first, second, { ...geometry, distance: NaN }), RangeError);
    assert.equal(world.addRevoluteTranslational(first, second, geometry), 0);
    assert.throws(() => world.linkMultipliers(0), RangeError);
    world.setVelocity(second, s.v2);
    world.setAngularVelocity(second, s.w2);
    if (!s.fixedFirst) {
        world.setVelocity(first, s.v1);
        world.setAngularVelocity(first, s.w1);
    }
    let replay;
    for (let step = 1; step <= 500; step++) {
        const incoming = [first, second].map(body => world.state(body).orientation);
        world.step(dt);
        const multipliers = world.linkMultipliers(0);
        assert.equal(multipliers.length, 4);
        const loads = world.linkReactions(0);
        if (step === 250) {
            replay = await createSystem(module);
            replay.restore(world.checkpoint());
            assert.throws(() => replay.linkMultipliers(0), RangeError);
        } else if (replay) {
            replay.step(dt);
            assert.deepEqual(replay.state(second), world.state(second));
            assert.deepEqual(replay.linkMultipliers(0), multipliers);
            assert.deepEqual(replay.linkReactions(0), loads);
        }
        if (step !== 1 && step % 10 !== 0) continue;
        const values = [scene, step, world.time];
        for (const body of [first, second]) {
            const { position, orientation, velocity, angularVelocity } = world.state(body);
            values.push(...position, ...orientation, ...velocity, ...angularVelocity);
        }
        values.push(...multipliers);
        // Loads about the mass center: force, then torque in the incoming body axes.
        loads.forEach(({ force, centerTorque }, i) => {
            if (i === 0 && s.fixedFirst) values.push(0, 0, 0, 0, 0, 0);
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
if (process.env.REPORT_ERRORS) console.error(`joint_revolute_translational wasm worst error: state ${worst.toExponential()}, loads ${worstLoad.toExponential()}`);
