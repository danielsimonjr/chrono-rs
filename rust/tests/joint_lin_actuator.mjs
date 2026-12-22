// ChLinkLockLinActuator through Wasm: the table of joint_lin_actuator.rs.
// Tolerances: pose and velocity 1e-11. A multiplier or load is mass * dv / dt, so its tolerance
// is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s), plus 1e-11 relative.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-lin-actuator.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005, g = -9.80665;
const add = (a, b) => a.map((v, i) => v + b[i]);
const scale = (a, s) => a.map(v => v * s);
const qrot = ([w, ...u], v) => {
    const c1 = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    const c2 = [u[1] * c1[2] - u[2] * c1[1], u[2] * c1[0] - u[0] * c1[2], u[0] * c1[1] - u[1] * c1[0]];
    return v.map((e, i) => e + 2 * (w * c1[i] + c2[i]));
};
const unit = (v) => scale(v, 1 / Math.hypot(...v));
const axisAngle = (axis, angle) => {
    const n = Math.hypot(...axis), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s];
};
const id = [1, 0, 0, 0];
const scenes = [
    { law: { kind: "ramp", intercept: 0, slope: 0.4 }, offset: 1, q: [axisAngle(unit([1, 2, 3]), 0.7), id],
      x2: [0.2, -0.1, 0.3], local: [[0, 0.1, 0.05], [0.05, 0.02, -0.03]], dir: unit([1, 0.3, -0.5]),
      distance: 1, fixedSecond: true, v: [[0.1, 0, 0], [0, 0, 0]], w: [[0.2, -0.1, 0.3], [0, 0, 0]] },
    { law: { kind: "sine", amplitude: 0.1, frequencyHz: 2, phase: 0.3, shift: 0.05 }, offset: 0.8,
      q: [axisAngle([0, 1, 0], 0.4), axisAngle(unit([1, 1, 0]), -0.3)], x2: [-0.5, 0.4, 1],
      local: [[-0.08, 0.03, 0.12], [0.1, -0.05, 0.02]], dir: unit([0.5, -1, 0.2]), distance: 0.88,
      fixedSecond: false, v: [[0.2, 0.1, 0], [-0.1, 0, 0.2]], w: [[0.3, 0, -0.2], [0, 0.4, 0.1]] },
    { law: { kind: "constant", value: 0.3 }, offset: 0.5, q: [axisAngle([1, 0, 0], 0.2), id], x2: [0, 0, 0],
      local: [[0.02, -0.05, 0.03], [0, 0, 0]], dir: [0, 1, 0], distance: 0.9, fixedSecond: true,
      v: [[0, 0, 0], [0, 0, 0]], w: [[0, 0, 0.5], [0, 0, 0]] },
];
const tolerance = (i, expected) => i < 2 ? 0 : i <= 28 ? 1e-11 : 1e-11 * 2 / dt + 1e-11 * Math.abs(expected);
let row = 0, worst = 0, worstLoad = 0;
for (const [scene, s] of scenes.entries()) {
    const world = await createSystem(module, [0, 0, g]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const qPoint = add(s.x2, qrot(s.q[1], s.local[1]));
    const pPoint = add(qPoint, scale(s.dir, s.distance));
    const first = world.addBody({ mass: 2, position: add(pPoint, scale(qrot(s.q[0], s.local[0]), -1)) });
    const second = world.addBody({ mass: 1, position: s.x2, fixed: s.fixedSecond });
    world.setOrientation(first, s.q[0]);
    world.setOrientation(second, s.q[1]);
    world.setInertia(first, [0.15, 0.15, 0.15]);
    world.setInertia(second, [0.08, 0.08, 0.08]);
    assert.throws(() => world.addLinActuator(first, first, pPoint, qPoint, s.law, s.offset), RangeError);
    assert.throws(() => world.addLinActuator(first, second, pPoint, qPoint, s.law, NaN), RangeError);
    assert.throws(() => world.addLinActuator(first, second, pPoint, qPoint, { kind: "bogus" }, s.offset), RangeError);
    assert.equal(world.addLinActuator(first, second, pPoint, qPoint, s.law, s.offset), 0);
    assert.throws(() => world.linkMultipliers(0), RangeError);
    world.setVelocity(first, s.v[0]);
    world.setAngularVelocity(first, s.w[0]);
    if (!s.fixedSecond) {
        world.setVelocity(second, s.v[1]);
        world.setAngularVelocity(second, s.w[1]);
    }
    let replay;
    for (let step = 1; step <= 400; step++) {
        const incoming = [first, second].map(body => world.state(body).orientation);
        world.step(dt);
        const multipliers = world.linkMultipliers(0);
        assert.equal(multipliers.length, 1);
        const loads = world.linkReactions(0);
        if (step === 200) {
            replay = await createSystem(module);
            replay.restore(world.checkpoint());
            assert.throws(() => replay.linkMultipliers(0), RangeError);
        } else if (replay) {
            replay.step(dt);
            assert.deepEqual(replay.state(first), world.state(first));
            assert.deepEqual(replay.linkMultipliers(0), multipliers);
            assert.deepEqual(replay.linkReactions(0), loads);
        }
        if (step !== 1 && step % 8 !== 0) continue;
        const values = [scene, step, world.time];
        for (const body of [first, second]) {
            const { position, orientation, velocity, angularVelocity } = world.state(body);
            values.push(...position, ...orientation, ...velocity, ...angularVelocity);
        }
        const l = multipliers[0];
        values.push(l, -l, 0, 0, 0, 0, 0);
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
if (process.env.REPORT_ERRORS) console.error(`joint_lin_actuator wasm worst error: state ${worst.toExponential()}, loads ${worstLoad.toExponential()}`);
