// ChLinkLockClearance through Wasm: the table of joint_clearance.rs, replayed by
// common/link_replay.mjs, and the impact steps from the C++ state. Tolerances are the ones of the
// native replay, and joint_clearance.rs gives the reason for the limit of the impact rows.
import assert from "node:assert/strict";
import { createSystem } from "../web/chrono.mjs";
import { about, add, dt, g, loadTable, qrot, replayLinks, scale } from "./common/link_replay.mjs";

const { module, rows } = await loadTable(new URL("joint-clearance.csv", import.meta.url), process.argv[2]);
const zero = [0, 0, 0], id = [1, 0, 0, 0];
const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const alongY = about(1, 0, 0, -Math.PI / 2), tilted = about(1, 2, 0, 0.6);
const scenes = [
    { q: [about(0, 1, 0, 0.3), id], x2: [0.2, -0.1, 0.3], local: [[0.05, 0.1, 0.12], zero], pin: alongY, hole: alongY,
      offset: zero, clearance: 0.05, fixedSecond: true, v: [[0.15, 0.02, 0], zero], w: [[0, 1.5, 0], zero] },
    { q: [about(0, 1, 0, 0.4), about(1, 1, 0, -0.3)], x2: [-0.5, 0.4, 1], local: [[-0.08, 0.03, 0.12], [0.1, -0.05, 0.02]],
      pin: tilted, hole: tilted, offset: qrot(tilted, [0.03, -0.02, 0.01]), clearance: 0.1, fixedSecond: false,
      v: [[0.6, 0.1, 0], [-0.4, 0, 0.2]], w: [[0.3, 0, -0.2], [0, 0.4, 0.1]] },
    { q: [about(1, 0, 0, 0.2), id], x2: zero, local: [[0.02, -0.05, 0.03], zero],
      pin: qmul(tilted, about(1, 0, 0, 3 * Math.PI / 180)), hole: tilted, offset: qrot(tilted, [0.09, 0.08, 0]),
      clearance: 0.1, fixedSecond: true, v: [zero, zero], w: [[0, 0, 0.5], zero] },
];
const impactSteps = rows.filter(row => row[0] === 3);
const impacts = await replayLinks({
    name: "joint_clearance", module, rows: rows.filter(row => row[0] < 3), scenes, impact: { wall: 31, velocityTolerance: 1e-10 },
    multipliers: 3, maxMass: 2, steps: 800, restart: 400, stride: 8,
    setup(world, s) {
        const hole = { position: add(s.x2, qrot(s.q[1], s.local[1])), rotation: s.hole };
        const pin = { position: add(hole.position, s.offset), rotation: s.pin };
        const first = world.addBody({ mass: 2, position: add(pin.position, scale(qrot(s.q[0], s.local[0]), -1)) });
        const second = world.addBody({ mass: 1, position: s.x2, fixed: s.fixedSecond });
        for (const [i, body] of [first, second].entries()) {
            world.setOrientation(body, s.q[i]);
            world.setInertia(body, i === 0 ? [0.15, 0.15, 0.15] : [0.08, 0.08, 0.08]);
        }
        assert.throws(() => world.addClearance(first, first, pin, hole, s.clearance), RangeError);
        assert.throws(() => world.addClearance(first, second, pin, hole, 0), RangeError);
        assert.throws(() => world.addClearance(first, second, pin, { position: zero }, s.clearance), RangeError);
        assert.equal(world.addClearance(first, second, pin, hole, s.clearance), 0);
        world.setVelocity(first, s.v[0]);
        world.setAngularVelocity(first, s.w[0]);
        if (!s.fixedSecond) {
            world.setVelocity(second, s.v[1]);
            world.setAngularVelocity(second, s.w[1]);
        }
        return [first, second];
    },
});
assert.deepEqual(impacts, [1, 1, 1]);
let worst = 0;
for (const row of impactSteps) {
    const s = scenes[row[2]], world = await createSystem(module, [0, 0, g]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const bodies = [0, 1].map(i => {
        const at = 3 + 13 * i, fixed = i === 1 && s.fixedSecond;
        const body = world.addBody({ mass: 2 - i, position: row.slice(at, at + 3), fixed });
        world.setOrientation(body, row.slice(at + 3, at + 7));
        world.setInertia(body, i === 0 ? [0.15, 0.15, 0.15] : [0.08, 0.08, 0.08]);
        if (!fixed) {
            world.setVelocity(body, row.slice(at + 7, at + 10));
            world.setAngularVelocity(body, row.slice(at + 10, at + 13));
        }
        return body;
    });
    const [pin, hole] = [29, 36].map(i => ({ position: row.slice(i, i + 3), rotation: row.slice(i + 3, i + 7) }));
    world.addClearance(...bodies, pin, hole, s.clearance);
    world.step(dt);
    bodies.flatMap(body => [...world.state(body).velocity, ...world.state(body).angularVelocity])
        .forEach((v, i) => { worst = Math.max(worst, Math.abs(v - row[43 + i])); });
    const wall = world.linkMultipliers(0)[2];
    assert.ok(Math.abs(wall - row[55]) <= 1e-11 * 2 / dt + 1e-11 * Math.abs(row[55]), `wall ${wall} vs ${row[55]}`);
}
assert.ok(impactSteps.length >= 3 && worst <= 1e-11, `impact steps: ${worst}`);
