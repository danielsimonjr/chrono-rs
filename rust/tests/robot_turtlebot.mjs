import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTurtlebot } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-turtlebot.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const mesh = name => readFile(new URL(`../../data/robot/turtlebot/${name}.obj`, import.meta.url), "utf8");
const [chassis, activeWheel, passiveWheel, rodShort, rodLong, plate1, plate2, plate3] = await Promise.all([
    "chassis", "active_wheel", "passive_wheel", "support_rod_short", "support_rod_long", "plate_1", "plate_2", "plate_3"].map(mesh));
const meshes = { chassis, activeWheel, passiveWheel, rodShort, rodLong, plate1, plate2, plate3 };
const turn = (axis, angle) => axis.map(a => a * Math.sin(angle / 2)).reduce((q, c, i) => (q[i + 1] = c, q), [Math.cos(angle / 2), 0, 0, 0]);
const mul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const rotation = mul(turn([0, 0, 1], 0.5), turn([0, 1, 0], 0.0625));
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
const worst = [0];
const near = (name, a, b, tolerance, slot) => {
    assert.equal(a.length, b.length, name);
    a.forEach((v, i) => {
        worst[slot] = Math.max(worst[slot], Math.abs(v - b[i]));
        assert.ok(Math.abs(v - b[i]) < tolerance, `${name} field ${i}: ${v} vs ${b[i]}`);
    });
};

const robot = await createTurtlebot(module, meshes, { position: [0.125, -0.25, 0.375], rotation });
const parts = robot.parts(), links = robot.links();
assert.deepEqual([parts.length, links.length, rows.length], [26, 40, 66]);
for (const [n, row] of rows.entries()) {
    if (row[0] === 0) {
        const p = parts[row[1]];
        near(`part ${n}`, [p.mass, ...p.position, ...p.com, ...p.inertia], [row[2], ...row.slice(3, 6), ...row.slice(10, 13), ...row.slice(13, 19)], 1e-11, 0);
        near(`part rotation ${n}`, sign(p.rotation, row.slice(6, 10)), row.slice(6, 10), 1e-11, 0);
    } else if (row[0] === 1) {
        const l = links[row[1]];
        assert.deepEqual([l.kind, l.first, l.second], [["lock", "revolute", "motor"][row[2]], row[3], row[4]]);
        near(`link ${n}`, l.position, row.slice(5, 8), 1e-11, 0);
        near(`link rotation ${n}`, sign(l.rotation, row.slice(8, 12)), row.slice(8, 12), 1e-11, 0);
    }
}
console.log(`robot-turtlebot: ${rows.length} samples, largest error ${worst[0]}`);

// The stepped replay is open. The motors must turn each wheel at the commanded speed
// about the chassis y axis, within 2 % of pi, and the base must fall freely.
const yAxis = q => [2 * (q[1] * q[2] - q[0] * q[3]), 1 - 2 * (q[1] * q[1] + q[3] * q[3]), 2 * (q[2] * q[3] + q[0] * q[1])];
const spin = (s, wheel) => {
    const y = yAxis(s.chassis.rotation);
    return [0, 1, 2].reduce((d, i) => d + (s[wheel].angularVelocity[i] - s.chassis.angularVelocity[i]) * y[i], 0);
};
let state;
for (let i = 0; i < 8; ++i) state = robot.step(1 / 512);
assert.ok(Math.abs(spin(state, "left") - Math.PI) < 0.02 * Math.PI && Math.abs(spin(state, "right") - Math.PI) < 0.02 * Math.PI);
assert.ok(Math.abs(state.chassis.speed[2] + 9.81 * 8 / 512) < 1e-3);
robot.setMotorSpeed(Math.PI, "left");
robot.setMotorSpeed(-0.5 * Math.PI, "right");
for (let i = 0; i < 24; ++i) state = robot.step(1 / 512);
assert.ok(Math.abs(spin(state, "left") + Math.PI) < 0.02 * Math.PI && Math.abs(spin(state, "right") - 0.5 * Math.PI) < 0.02 * Math.PI);
assert.equal(state.time, 32 / 512);

await assert.rejects(createTurtlebot(module, { ...meshes, rodLong: "v 0 0 0\n" }), RangeError);
await assert.rejects(createTurtlebot(module, { ...meshes, extra: "x" }), RangeError);
await assert.rejects(createTurtlebot(module, meshes, { position: [0, 0, NaN] }), RangeError);
await assert.rejects(createTurtlebot(module, meshes, { speed: 1 }), RangeError);
assert.throws(() => robot.setMotorSpeed(NaN, "left"), RangeError);
assert.throws(() => robot.setMotorSpeed(1, "middle"), RangeError);
assert.throws(() => robot.step(0), RangeError);
