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
assert.deepEqual([parts.length, links.length, rows.length], [26, 40, 130]);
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
console.log(`robot-turtlebot assembly: 66 samples, largest error ${worst[0]}`);

// The C++ run uses ChSolverPSOR with 40000 sweeps, within 4e-12 of its limit. The
// rigid joints are redundant, so an unconverged PSOR iterate depends on the row
// formulation: at 2000 sweeps the Rust and C++ iterates differ by 1.5e-4. The replay
// uses 20000 sweeps, which leave 2.3e-9 to the converged Rust result in the first
// step. The tolerance covers that residual of the iteration.
const STEP_TOLERANCE = 5e-9;
worst.push(0);
robot.setSolverSweeps(20000);
let steps = 0;
for (const [n, row] of rows.entries()) {
    if (row[0] !== 2) continue;
    if (row[1] === 24) {
        robot.setMotorSpeed(-2.5 * Math.PI, "left");
        robot.setMotorSpeed(0.75 * Math.PI, "right");
    }
    const s = robot.step(1 / 512);
    const actual = [s.time, ...s.left.speed, ...s.left.angularVelocity, ...s.right.speed, ...s.right.angularVelocity,
        ...s.chassis.position, ...sign(s.chassis.rotation, row.slice(18, 22)), ...s.chassis.speed, ...s.chassis.angularVelocity];
    near(`step ${n}`, actual, row.slice(2), STEP_TOLERANCE, 1);
    steps++;
}
assert.equal(steps, 64);
console.log(`robot-turtlebot steps: ${steps} samples, largest error ${worst[1]}`);
assert.throws(() => robot.setSolverSweeps(0));
