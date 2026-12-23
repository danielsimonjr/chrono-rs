// Replays fmi-units.csv through Wasm: the compiled FMU_PathFollowerDriver units in
// co-simulation and model exchange (compiled derivatives). Tolerance as in
// fmi_units.rs: 1e-11 absolute; the frame is rebuilt with Math.cos and Math.sin.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFmiPathFollower } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fmi-units.csv", import.meta.url), "utf8");
const path = await readFile(new URL("../../data/vehicle/paths/ISO_double_lane_change.txt", import.meta.url), "utf8");
const table = kind => csv.trim().split("\n").filter(l => l.startsWith(kind + ",")).map(l => l.split(",").slice(1).map(Number));
const TOL = 1e-11;
let worst = 0;
const close = (what, a, e) => {
    const err = Math.abs(a - e);
    assert.ok(err <= TOL, `${what}: ${a} vs ${e}`);
    worst = Math.max(worst, err);
};
function frame(unit, [x, y, yaw, speed, target]) {
    const values = {
        "ref_frame.pos.x": x, "ref_frame.pos.y": y, "ref_frame.pos.z": 0.3,
        "ref_frame.rot.e0": Math.cos(yaw / 2), "ref_frame.rot.e1": 0, "ref_frame.rot.e2": 0,
        "ref_frame.rot.e3": Math.sin(yaw / 2), "ref_frame.pos_dt.x": speed * Math.cos(yaw),
        "ref_frame.pos_dt.y": speed * Math.sin(yaw), "ref_frame.pos_dt.z": 0, target_speed: target,
    };
    for (const [n, v] of Object.entries(values)) unit.setReal(n, v);
}

const cs = table("cs");
assert.equal(cs.length, 241);
const driver = await createFmiPathFollower(module, path);
driver.enterInitializationMode();
for (const [n, v] of [["step_size", 0.004], ["Ki_steering", 0.05], ["Kd_steering", 0.02], ["Kp_speed", 0.6],
    ["throttle_threshold", 0.3], ["look_ahead_dist", 4.5]]) driver.setReal(n, v);
driver.exitInitializationMode();
["init_loc.x", "init_loc.y", "init_yaw"].forEach((n, i) => close(n, driver.getReal(n), cs[0][3 + i]));
assert.throws(() => driver.setReal("Kp_steering", 2), RangeError);
let t = 0;
for (const r of cs.slice(1)) {
    frame(driver, r.slice(3, 8));
    driver.doStep(t, r[2]);
    t += r[2];
    ["steering", "throttle", "braking"].forEach((n, i) => close(n, driver.getReal(n), r[8 + i]));
}
assert.throws(() => driver.doStep(t, 1000), RangeError);
close("time", driver.time(), t);

const [rising] = table("cs2");
const sample = await readFile(new URL("../../data/vehicle/paths/sample.txt", import.meta.url), "utf8");
const second = await createFmiPathFollower(module, sample);
second.enterInitializationMode();
second.exitInitializationMode();
["init_loc.x", "init_loc.y", "init_yaw"].forEach((n, i) => close(n, second.getReal(n), rising[3 + i]));

const me = table("me");
assert.equal(me.length, 200);
const modex = await createFmiPathFollower(module, path, { modelExchange: true, compiledQuirks: true });
modex.enterInitializationMode();
for (const [n, v] of [["Ki_steering", 0.05], ["Ki_speed", 0.1], ["throttle_threshold", 0.3], ["look_ahead_dist", 4.5]]) modex.setReal(n, v);
modex.exitInitializationMode();
const names = ["steering", "throttle", "braking", "sentinel_loc.x", "sentinel_loc.y", "sentinel_loc.z",
    "target_loc.x", "target_loc.y", "target_loc.z", "err_lat", "err_long"];
let q = [0.01, -0.02];
for (const r of me) {
    modex.setTime(r[1]);
    modex.setContinuousStates(q);
    frame(modex, r.slice(3, 8));
    const d = modex.getDerivatives();
    names.forEach((n, i) => close(n, modex.getReal(n), r[8 + i]));
    close("der0", d[0], r[19]);
    close("der1", d[1], r[20]);
    q = [q[0] + r[2] * d[0], q[1] + r[2] * d[1]];
}
assert.throws(() => modex.setContinuousStates([0, NaN]), RangeError);
await assert.rejects(createFmiPathFollower(module, "x".repeat(1048577)), RangeError);
console.log(`fmi-units: ${cs.length + me.length} rows, largest error ${worst}`);
