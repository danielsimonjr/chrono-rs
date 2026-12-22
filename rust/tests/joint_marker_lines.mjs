// ChLinkLockTrajectory and ChLinkLockPointSpline through Wasm: the table of joint_marker_lines.rs,
// replayed by common/link_replay.mjs.
import assert from "node:assert/strict";
import { about, add, loadTable, qrot, replayLinks, scale } from "./common/link_replay.mjs";

const { module, rows } = await loadTable(new URL("joint-marker-lines.csv", import.meta.url), process.argv[2]);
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

await replayLinks({
    name: "joint_marker_lines", module, rows, scenes, maxMass: 2, multipliers: scene => scenes[scene].spline ? 2 : 3,
    setup(world, s) {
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
        return [first, second];
    },
});
