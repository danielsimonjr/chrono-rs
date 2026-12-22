// ChLinkMotionImposed through Wasm: the table of joint_motion_imposed.rs, replayed by
// common/link_replay.mjs. Tolerances are the ones of the native replay.
import assert from "node:assert/strict";
import { about, loadTable, replayLinks } from "./common/link_replay.mjs";

const { module, rows } = await loadTable(new URL("joint-motion-imposed.csv", import.meta.url), process.argv[2]);
const id = [1, 0, 0, 0], zero = [0, 0, 0];
const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });
const sine = (amplitude, frequencyHz, phase, shift) => ({ kind: "sine", amplitude, frequencyHz, phase, shift });
const constant = value => ({ kind: "constant", value });
const at = [0.1, 0.2, 0.3], at2 = [0.2, -0.1, 0.4];
const scenes = [
    { sequence: "cardan-xyz", position: [ramp(0, 0.5), sine(0.1, 1.5, 0, 0), constant(0.05)],
      angles: [ramp(0, 0.4), sine(0.1, 0.8, 0, 0), constant(0)],
      frame: [{ position: at, rotation: about(0, 1, 0, 0.3) }, { position: at, rotation: about(0, 1, 0, 0.3) }],
      q: [about(0, 1, 0, 0.3), about(0, 1, 0, 0.3)], x: [at, at], fixedSecond: true,
      v: [[0, 0, 0.1], zero], w: [[0.1, 0, 0.2], zero] },
    { sequence: "cardan-xyz", position: [sine(0.2, 1, 0.3, 0.1), ramp(0.05, -0.3), constant(-0.02)],
      angles: [sine(0.3, 0.7, 0, 0.1), ramp(0.1, 0.2), sine(0.2, 1.2, 0.4, 0)],
      frame: [{ position: zero, rotation: about(1, 0, 0, 0.2) }, { position: [0.05, -0.02, 0], rotation: about(0, 0, 1, 0.4) }],
      q: [about(1, 0, 0, 0.2), about(1, 1, 0, 0.5)], x: [zero, [0.05, -0.02, 0]], fixedSecond: false,
      v: [[0, 0.1, 0], [0.05, 0, 0]], w: [[0.2, 0, 0.1], [0, 0.1, 0.1]] },
    { sequence: "euler-zxz", position: [ramp(0.02, 0.1), constant(0), sine(0.05, 2, 0, 0)],
      angles: [ramp(0.3, 0.2), constant(0.5), ramp(0, 0.3)],
      frame: [{ position: at2, rotation: id }, { position: at2, rotation: id }], q: [id, id], x: [at2, at2],
      fixedSecond: true, v: [zero, zero], w: [zero, zero] },
];
await replayLinks({
    name: "joint_motion_imposed", module, rows, scenes, multipliers: 6, maxMass: 2,
    setup(world, s) {
        const first = world.addBody({ mass: 2, position: s.x[0] });
        const second = world.addBody({ mass: 1, position: s.x[1], fixed: s.fixedSecond });
        for (const [i, body] of [first, second].entries()) {
            world.setOrientation(body, s.q[i]);
            world.setInertia(body, i === 0 ? [0.15, 0.15, 0.15] : [0.08, 0.08, 0.08]);
        }
        assert.throws(() => world.addMotionImposed(first, first, s.frame[0], s.frame[1], s.position, s.angles, s.sequence), RangeError);
        assert.throws(() => world.addMotionImposed(first, second, s.frame[0], s.frame[1], s.position, s.angles, "bogus"), RangeError);
        assert.equal(world.addMotionImposed(first, second, s.frame[0], s.frame[1], s.position, s.angles, s.sequence), 0);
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
