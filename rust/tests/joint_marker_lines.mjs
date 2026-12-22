// ChLinkLockTrajectory and ChLinkLockPointSpline through Wasm: the table of joint_marker_lines.rs.
// Tolerances: pose and velocity 1e-11. A multiplier or load is mass * dv / dt, so its tolerance
// is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s), plus 1e-11 relative.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-marker-lines.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005, g = -9.80665;
const add = (a, b) => a.map((v, i) => v + b[i]);
const scale = (a, s) => a.map(v => v * s);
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
const at = ([a, b], s) => a.map((v, i) => v * (1 - s) + b[i] * s);
const scenes = [
    { spline: false, law: { kind: "ramp", intercept: 0.1, slope: 0.8 }, modulo: false,
      line: [[0.1, 0.2, 0.3], [1.1, 0.4, -0.2]], s0: 0.1, q: [about(0, 1, 0, 0.5), about(1, 2, 3, 0.7)],
      x2: [0.3, -0.2, 0.5], local1: [0.05, -0.02, 0.1], error: [0.002, -0.001, 0.0015], fixedSecond: true,
      v: [[0.1, 0, 0.05], zero], w: [[0.2, 0, 0.1], zero] },
    { spline: false, law: { kind: "sine", amplitude: 0.4, frequencyHz: 1.5, phase: 0.2, shift: 0.5 },
      modulo: false, line: [zero, [0.6, 0.6, 0.3]], s0: 0.4 * Math.sin(0.2) + 0.5, q: [id, about(1, 0, 0, -0.4)],
      x2: [-0.2, 0.1, 0.8], local1: [0, 0.1, 0], error: zero, fixedSecond: false,
      v: [zero, zero], w: [zero, [0.1, 0.2, 0]] },
    { spline: false, law: { kind: "ramp", intercept: 0.9, slope: 2 }, modulo: true,
      line: [zero, [0.5, 0, 0.5]], s0: 0.9, q: [id, about(0, 0, 1, 0.3)], x2: zero, local1: [0, 0, 0.05],
      error: zero, fixedSecond: true, v: [zero, zero], w: [zero, zero] },
    { spline: true, line: [[-0.5, 0, 0], [0.5, 0, 0]], q: [about(0, 0, 1, 0.4), about(0, 1, 0, -0.35)],
      x2: zero, local1: [0.03, 0.02, -0.01], point: [0.1, 0.01, -0.02], error: zero, fixedSecond: true,
      v: [[0.2, 0, 0.1], zero], w: [zero, zero], tolerance: 1e-6 },
    { spline: true, line: [[-1, 0.5, 0], [1, 0.5, 0.4]], q: [about(1, 0, 0, -0.3), about(1, 1, 0, 0.3)],
      x2: [0.2, -0.1, 0.3], local1: [-0.02, 0.04, 0.03], point: [0.2, 0.55, 0.1], error: zero,
      fixedSecond: false, v: [[0, 0.1, 0], [0.05, 0, 0]], w: [[0.1, 0.2, 0.3], [0, 0.1, 0]], tolerance: 1e-6 },
    { spline: true, line: [[-0.5, 0, 0], [0.5, 0, 0]], q: [id, id], x2: zero, local1: zero,
      point: [0.7, 0.02, 0], error: zero, fixedSecond: true, v: [zero, zero], w: [zero, zero], tolerance: 1e-3 },
];
const tolerance = (i, expected) => i < 2 ? 0 : i <= 28 ? 1e-11 : 1e-11 * 2 / dt + 1e-11 * Math.abs(expected);
let row = 0, worst = 0, worstLoad = 0;
for (const [scene, s] of scenes.entries()) {
    const world = await createSystem(module, [0, 0, g]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const pWorld = add(s.x2, qrot(s.q[1], s.spline ? s.point : at(s.line, s.s0)));
    // The wrapper has no position setter, so body 1 starts at its displaced position and
    // marker 1 is described there.
    const start = add(add(pWorld, scale(qrot(s.q[0], s.local1), -1)), s.error);
    const first = world.addBody({ mass: 2, position: start });
    const second = world.addBody({ mass: 1, position: s.x2, fixed: s.fixedSecond });
    world.setOrientation(first, s.q[0]);
    world.setOrientation(second, s.q[1]);
    world.setInertia(first, [0.15, 0.15, 0.15]);
    world.setInertia(second, [0.08, 0.08, 0.08]);
    const joint = s.spline
        ? () => world.addPointSpline(first, second, pWorld, s.line, s.tolerance)
        : () => world.addTrajectory(first, second, s.local1, s.line, s.law, s.modulo);
    assert.throws(() => (s.spline ? world.addPointSpline(first, first, pWorld, s.line, s.tolerance)
        : world.addTrajectory(first, first, s.local1, s.line, s.law, s.modulo)), RangeError);
    assert.throws(() => (s.spline ? world.addPointSpline(first, second, pWorld, s.line, -1)
        : world.addTrajectory(first, second, s.local1, s.line, { kind: "bogus" }, s.modulo)), RangeError);
    assert.equal(joint(), 0);
    assert.throws(() => world.linkMultipliers(0), RangeError);
    world.setVelocity(first, s.v[0]);
    world.setAngularVelocity(first, s.w[0]);
    if (!s.fixedSecond) {
        world.setVelocity(second, s.v[1]);
        world.setAngularVelocity(second, s.w[1]);
    }
    const count = s.spline ? 2 : 3;
    let replay;
    for (let step = 1; step <= 300; step++) {
        const incoming = [first, second].map(body => world.state(body).orientation);
        world.step(dt);
        const multipliers = world.linkMultipliers(0);
        assert.equal(multipliers.length, count);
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
if (process.env.REPORT_ERRORS) console.error(`joint_marker_lines wasm worst error: state ${worst.toExponential()}, loads ${worstLoad.toExponential()}`);
