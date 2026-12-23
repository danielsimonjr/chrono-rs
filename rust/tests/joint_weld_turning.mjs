// A weld or ball joint on a turning body through Wasm: the table of joint_weld_turning.rs (ChLinkMateFix,
// ChLinkLockLock, ChLinkLockSpherical and ChLinkMateSpherical with body 1 displaced after the joint is set up; scenes 6
// to 8 with ten times the offset, above the recovery clamp).
// Tolerance 1e-11 relative to the larger of one and the expected value; linkReactions gives GetReaction1 and
// GetReaction2. A rejected call adds no joint: the next
// accepted one takes the next index.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-weld-turning.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 1350);
const TOLERANCE = 1e-11;
// The reactions are the multipliers of the iterative solve divided by the step, which carries the rounding of the
// solved velocities times 1/dt: 1e-9 relative.
const REACTION = 1e-9;
const turn = (axis, a) => [Math.cos(a / 2), ...axis.map(x => x * Math.sin(a / 2))];
const mul = ([w1, x1, y1, z1], [w2, x2, y2, z2]) => [
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2];
const cross = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x];
const sub = (u, v) => u.map((x, i) => x - v[i]);
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
let worst = 0, worstReaction = 0;
for (let scene = 0; scene < 9; scene++) {
    const hinged = scene < 2 || scene === 4;
    const offset = scene >= 6 ? 10 : 1;
    const world = await createSystem(module, hinged ? [0, -9.81, 0] : [0, 0, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    const p1 = hinged ? [0.5, 0.2, 0] : [0.3, -0.2, 0.1], p2 = hinged ? [0.1, 0, 0] : [0, 0, 0];
    const q1 = hinged ? [1, 0, 0, 0] : turn([0, 1, 0], 0.5), q2 = hinged ? [1, 0, 0, 0] : turn([1, 0, 0], 0.3);
    const omega = hinged ? [0, 0, 3] : [1, 2, 5], point = hinged ? [0.4, 0.1, 0.05] : [0.1, 0, 0.2];
    const truss = world.addBody({ mass: 1, fixed: true });
    const b1 = world.addBody({ mass: 1.5, position: p1 });
    const b2 = world.addBody({ mass: 3, position: p2 });
    world.setInertia(b1, [0.02, 0.03, 0.04]);
    world.setInertia(b2, [0.2, 0.25, 0.3]);
    world.setOrientation(b1, q1);
    world.setOrientation(b2, q2);
    if (hinged) world.addLockRevolute(b2, truss, [0, 0, 0], [1, 0, 0, 0]);
    const add = scene < 4 || scene === 6 || scene === 7 ? world.addWeld : world.addLockSpherical;
    assert.throws(() => add(b1, b1, point), RangeError);
    assert.throws(() => add(b1, 9, point), RangeError);
    assert.throws(() => add(b1, b2, [NaN, 0, 0]), RangeError);
    assert.throws(() => add(b1, b2, [Infinity, 0, 0]), RangeError);
    if (scene === 0) {
        // A pair of fixed bodies is refused; the extra body comes last, so the other handles stay.
        const ground = world.addBody({ mass: 1, fixed: true });
        assert.throws(() => add(truss, ground, point), RangeError);
    }
    const joints = hinged ? 1 : 0;
    assert.equal(add(b1, b2, point), joints);
    const centre = hinged ? [0, 0, 0] : p2;
    world.setPosition(b1, [p1[0] + 4e-4 * offset, p1[1] - 3e-4 * offset, p1[2] + 2e-4 * offset]);
    world.setOrientation(b1, mul(q1, turn([0.6, 0, 0.8], 9e-4 * offset)));
    world.setAngularVelocity(b1, omega);
    world.setVelocity(b1, cross(omega, sub(p1, centre)));
    world.setAngularVelocity(b2, omega);
    world.setVelocity(b2, cross(omega, sub(p2, centre)));
    for (const v of rows.filter(r => r[0] === scene)) {
        world.step(1e-3);
        const actual = [world.time], expected = [v[2]];
        for (const [k, b] of [b1, b2].entries()) {
            const s = world.state(b), at = 3 + 13 * k;
            actual.push(...s.position, ...sign(s.orientation, v.slice(at + 3, at + 7)), ...s.velocity,
                ...s.angularVelocity);
            expected.push(...v.slice(at, at + 13));
        }
        actual.forEach((a, i) => {
            const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
            worst = Math.max(worst, error);
            assert.ok(error < TOLERANCE, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${expected[i]}`);
        });
        // GetReaction1 and GetReaction2 in world axes, each about the marker of its body.
        world.linkReactions(joints).forEach((load, k) => {
            [...load.force, ...load.torque].forEach((a, j) => {
                const e = v[29 + 6 * k + j];
                const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
                worstReaction = Math.max(worstReaction, error);
                assert.ok(error < REACTION, `scene ${scene} step ${v[1]} reaction ${k} field ${j}: ${a} vs ${e}`);
            });
        });
    }
}
console.log(`joint-weld-turning: ${rows.length} samples, largest error ${worst}, reactions ${worstReaction}`);
