// The family accessors of FmuChronoUnit through Wasm on FMU_PathFollowerDriver: the
// co-simulation rows of fmi-units.csv (the compiled unit) with setFrameMovingVariable and
// getVecVariable, the round trip of every family and rejected calls. Tolerance as in
// fmi_families.rs: 1e-11 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFmiPathFollower } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fmi-units.csv", import.meta.url), "utf8");
const path = await readFile(new URL("../../data/vehicle/paths/ISO_double_lane_change.txt", import.meta.url), "utf8");
const cs = csv.trim().split("\n").filter(l => l.startsWith("cs,")).map(l => l.split(",").slice(1).map(Number));
const TOL = 1e-11;
const unit = await createFmiPathFollower(module, path);
unit.enterInitializationMode();
for (const [n, v] of [["step_size", 0.004], ["Ki_steering", 0.05], ["Kd_steering", 0.02], ["Kp_speed", 0.6],
    ["throttle_threshold", 0.3], ["look_ahead_dist", 4.5]]) unit.setReal(n, v);
unit.exitInitializationMode();
const init = unit.getVecVariable("init_loc");
assert.ok(Math.abs(init[0] - cs[0][3]) <= TOL && Math.abs(init[1] - cs[0][4]) <= TOL);
let t = 0, worst = 0;
for (const r of cs.slice(1)) {
    const [x, y, yaw, speed] = r.slice(3, 7);
    unit.setFrameMovingVariable("ref_frame", {
        pos: [x, y, 0.3], rot: [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)],
        posDt: [speed * Math.cos(yaw), speed * Math.sin(yaw), 0], rotDt: [0, 0, 0, 0],
    });
    unit.setReal("target_speed", r[7]);
    unit.doStep(t, r[2]);
    t += r[2];
    ["steering", "throttle", "braking"].forEach((n, i) => {
        const e = Math.abs(unit.getReal(n) - r[8 + i]);
        assert.ok(e <= TOL, n);
        worst = Math.max(worst, e);
    });
}
// Round trips.
const moving = { pos: [1, -2, 3.5], rot: [0.5, 0.5, -0.5, 0.5], posDt: [-0.25, 4, -0], rotDt: [0.1, -0.2, 0.3, -0.4] };
unit.setFrameMovingVariable("ref_frame", moving);
assert.deepEqual(unit.getFrameMovingVariable("ref_frame"), moving);
assert.ok(Object.is(unit.getReal("ref_frame.pos_dt.z"), -0));
assert.deepEqual(unit.getCoordsysVariable("ref_frame"), { pos: moving.pos, rot: moving.rot });
assert.deepEqual(unit.getFrameVariable("ref_frame"), { pos: moving.pos, rot: moving.rot });
unit.setFrameVariable("ref_frame", { pos: [7, 8, 9], rot: [1, 0, 0, 0] });
assert.deepEqual(unit.getCoordsysVariable("ref_frame"), { pos: [7, 8, 9], rot: [1, 0, 0, 0] });
unit.setCoordsysVariable("ref_frame", { pos: [6, 5, 4], rot: [0, 1, 0, 0] });
unit.setVecVariable("ref_frame.pos_dt", [1, 2, 3]);
unit.setQuatVariable("ref_frame.rot_dt", [4, 3, 2, 1]);
assert.deepEqual(unit.getVecVariable("ref_frame.pos_dt"), [1, 2, 3]);
assert.deepEqual(unit.getQuatVariable("ref_frame.rot_dt"), [4, 3, 2, 1]);
assert.equal(unit.getReal("ref_frame.pos.x"), 6);
// Rejections keep the unit.
const before = unit.getFrameMovingVariable("ref_frame");
for (const bad of [() => unit.getVecVariable("nothing"), () => unit.setVecVariable("nothing", [0, 0, 0]),
    () => unit.setVecVariable("ref_frame.pos", [1, 2]), () => unit.setVecVariable("ref_frame.pos", [1, 2, NaN]),
    () => unit.setVecVariable("init_loc", [5, 5, 5]), () => unit.getVecVariable("x".repeat(257)),
    () => unit.setQuatVariable("ref_frame\trot", [1, 0, 0, 0])]) {
    assert.throws(bad, RangeError);
}
assert.deepEqual(unit.getFrameMovingVariable("ref_frame"), before);
console.log(`fmi_families: ${cs.length - 1} rows, largest error ${worst}`);
