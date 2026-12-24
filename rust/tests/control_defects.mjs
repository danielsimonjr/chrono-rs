import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAdaptiveSpeedController, createPathController } from "../web/chrono.mjs";

// The defects of the compiled steering and speed controllers that the port does not copy.
// Each scenario holds the compiled output and the documented one; Wasm must give the documented one.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("control-defects.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const scenarios = id => rows.filter(row => row[0] === id);

const knots = (list, handle) => `${list.length} 9\n` + list.map(([x, y, z]) =>
    [x, y, z, x - handle, y, z, x + handle, y, z].join(" ")).join("\n");
const axis = knots([[-100, 0, 0], [0, 0, 0], [100, 0, 0], [200, 0, 0]], 100 / 3);
const dlc = knots([[-30, 0, 0], [15, 0, 0.1], [45, 4.825, 0.1], [70, 4.825, 0.1], [95, 0.2, 0.1], [210, 0.2, 0.1]], 25 / 3);
const pose = (x, y, yaw, speed, slip = 0) => ({
    position: [x, y, 0], rotation: [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)],
    velocity: [speed * Math.cos(yaw + slip), speed * Math.sin(yaw + slip), 0],
});
const near = (label, actual, expected, tolerance) =>
    assert.ok(Math.abs(actual - expected) < tolerance, `${label}: ${actual} vs ${expected}`);

// 1. Pure pursuit tracks the target and takes the angle.
assert.equal(scenarios(1).length, 6);
for (const [, , x, y, yaw, compiled, documented, expected, area, angle, targetX] of scenarios(1)) {
    const c = await createPathController(module, axis, { type: "pp", lookahead: 4, maxWheelAngle: 0.5, wheelBase: 2.8 });
    const frame = pose(x, y, yaw, 5);
    c.reset(frame);
    const s = c.advance(frame, 0, 0.1);
    near("documented output", s.raw, documented, 1e-11);
    near("analytic output", s.raw, expected, 1e-3);
    near("tracked target", s.target[0], targetX, 1e-3);
    assert.ok(Math.abs(s.raw - compiled) > 0.05 && Math.abs(area - angle) > 0.1);
}

// 2 and 3. The SR controller keeps its gains over a reset and takes the documented arguments.
const sr = async () => {
    const c = await createPathController(module, dlc,
        { type: "sr", gains: [0.05, 2], previewTime: 0.5, maxWheelAngle: 0.5, axleSpace: 3 });
    c.reset(pose(-15, 1.2, 0.1, 7));
    return c;
};
for (const [id, compiledIndex, expectedIndex] of [[2, 6, 7], [3, 6, 7]]) {
    const c = await sr();
    for (const row of scenarios(id)) {
        const s = c.advance(pose(row[2], row[3], row[4], row[5]), 0, 0.125);
        near(`output of scenario ${id}`, Math.max(-1, Math.min(1, s.raw)), row[expectedIndex], 1e-11);
        if (id === 3) assert.equal(row[compiledIndex], 0);
        else if (row[1] > 0) assert.ok(Math.abs(s.raw - row[compiledIndex]) > 0.05);
    }
}
// 4. The compiled search of a closed path has no end; here it ends.
assert.equal(scenarios(4)[0][2], 124);
const square = "4 3\n0 0 0\n100 0 0\n100 100 0\n0 100 0";
const closed = await createPathController(module, square,
    { type: "sr", closed: true, gains: [0.1, 0], maxWheelAngle: 0.5, axleSpace: 3 });
closed.reset(pose(999, 1000, 0, 0));
assert.equal(closed.advance(pose(999, 1000, 0, 0), 0, 0.1).sentinel.length, 3);

// 5. The XT heading error uses the chassis heading below 1 m/s.
for (const [, , speed, compiled, expected] of scenarios(5)) {
    const c = await createPathController(module, axis, { type: "xt", lookahead: 3, gains: [0.4, 0, 1, 0], maxWheelAngle: 0.45 });
    const frame = pose(0, 1, 0.5, speed, 0.3);
    c.reset(frame);
    const s = c.advance(frame, 0, 0.1);
    near("heading channel", s.raw, expected, 1e-9);
    if (speed < 1) assert.ok(Math.abs(s.raw - compiled) > 0.2);
}

// 6. The Stanley timer clears the integral.
{
    const c = await createPathController(module, axis, { type: "stanley", lookahead: 5, gains: [0, 0.01, 0], maxWheelAngle: 0.5 });
    c.reset(pose(-50, 1, 0, 2));
    for (const [, k, time, compiled, expected] of scenarios(6)) {
        const s = c.advance(pose(-50 + 2 * k, 1, 0, 2), time, 1);
        near("output with the integral reset", s.raw, expected, 1e-5);
        if (k >= 30) assert.ok(Math.abs(compiled - expected) > 0.05);
    }
}

// 7 and 8. The adaptive speed controller scales the distance and rejects a time gap of zero.
const rest = pose(0, 0, 0, 1);
for (const [, , distance, compiled, expected] of scenarios(7)) {
    const c = await createAdaptiveSpeedController(module, { gains: [1, 0, 0] });
    c.reset(rest);
    const { output } = c.advance(rest, { targetSpeed: 12, followingTime: 3, minDistance: 2, distance }, 0.1);
    near("documented output", output, expected, 1e-11);
    if (distance !== 1) assert.ok(Math.abs(output - compiled) > 0.3);
    // compiled_quirks: the C++ scaling (ChAdaptiveSpeedController.cpp:89 and :115).
    const q = await createAdaptiveSpeedController(module, { gains: [1, 0, 0] });
    q.setCompiledQuirks(true);
    q.reset(rest);
    near("compiled output", q.advance(rest, { targetSpeed: 12, followingTime: 3, minDistance: 2, distance }, 0.1).output,
        compiled, 1e-11);
}
// Analytic, at 1 m/s: distance 1.9 m scales to 2.8 m in the C++ code, above the minimum: no braking.
const quirky = await createAdaptiveSpeedController(module, { gains: [1, 0, 0] });
quirky.setCompiledQuirks(true);
quirky.reset(rest);
near("compiled 1.9 m", quirky.advance(rest, { targetSpeed: 12, followingTime: 3, minDistance: 2, distance: 1.9 }, 0.1).output,
    2.8 / 3 - 1, 1e-12);
assert.throws(() => quirky.setCompiledQuirks(1), RangeError);
assert.deepEqual(scenarios(8)[0].slice(2), [-1, 1]);
const speed = await createAdaptiveSpeedController(module, { gains: [1, 0, 0] });
speed.reset(rest);
assert.throws(() => speed.advance(rest, { targetSpeed: 12, followingTime: 0, minDistance: 2, distance: 5 }, 0.1), RangeError);
assert.ok(Number.isFinite(speed.advance(rest, { targetSpeed: 12, followingTime: 3, minDistance: 2, distance: 5 }, 0.1).output));
console.log(`${rows.length} rows: every scenario gives the documented output`);
