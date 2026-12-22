// ChLinkRevoluteTranslational through Wasm: the table of joint_revolute_translational.rs, replayed
// by common/link_replay.mjs (500 steps, restart at 250, every tenth step; largest mass 3 kg).
import assert from "node:assert/strict";
import { add, loadTable, qrot, replayLinks, scale } from "./common/link_replay.mjs";

const { module, rows } = await loadTable(new URL("joint-revolute-translational.csv", import.meta.url), process.argv[2]);
const qmul = ([aw, ax, ay, az], [bw, bx, by, bz]) => [
    aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw];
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
await replayLinks({
    name: "joint_revolute_translational", module, rows, scenes, multipliers: 4, maxMass: 3, steps: 500,
    restart: 250, stride: 10,
    setup(world, s) {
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
        return [first, second];
    },
});
