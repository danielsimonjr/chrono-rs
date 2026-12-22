// ChLinkLockPulley through Wasm: the table of joint_lock_pulley.rs, replayed by common/link_replay.mjs.
// The state tolerance is 3e-11, as in the native replay: the belt constraint is zero up to rounding,
// the solver divides it by the step, and 300 steps add up to 6e-11 at most.
import assert from "node:assert/strict";
import { about, add, loadTable, qrot, replayLinks } from "./common/link_replay.mjs";

const { module, rows } = await loadTable(new URL("joint-lock-pulley.csv", import.meta.url), process.argv[2]);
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
await replayLinks({
    name: "joint_lock_pulley", module, rows, scenes, multipliers: 1, maxMass: 2, stateTolerance: 3e-11,
    setup(world, s) {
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
        return [first, second];
    },
});
