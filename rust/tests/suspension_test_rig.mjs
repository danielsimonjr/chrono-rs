// The suspension test rig replayed through Wasm from the real Chrono classes. The CSV is the file that the native
// test reads (suspension_test_rig.rs), with the same inputs and outputs. Tolerance: 1e-14 relative to
// max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
WebAssembly.instantiate = instantiate;
const memoryBytes = () => instances[0].memory.buffer.byteLength;
const rows = (await readFile(new URL("suspension-test-rig.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-14;
const STEP = 1e-3;
// Limit and ride height of each case, from its rig file; case 4 has no ride height.
const SPECS = [[0.15, 0.5], [0.15, 0.5], [0.15, 0.55], [0.07, 0.55], [0.15, -1]];

let worst = 0;
const near = (a, e, what) => {
    const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
    worst = Math.max(worst, error);
    assert.ok(error <= TOLERANCE, `${what}: ${a} vs ${e}`);
};
let count = 0;
for (let h = 0; h < rows.length;) {
    const head = rows[h];
    assert.equal(head[0], 0);
    let e = h + 1;
    while (e < rows.length && rows[e][0] === 1) e++;
    const list = rows.slice(h + 1, e);
    h = e;
    const [, c, pushrod, n] = head;
    const axles = Array.from({ length: n }, (_, i) => {
        const a = head.slice(7 + 15 * i);
        return { spindles: [a.slice(2, 5), a.slice(5, 8)], tireRadius: a[1] };
    });
    const steps = list.map(r => {
        const d = r.slice(5), before = d.slice(4 * n), after = before.slice(4 * n);
        return { time: r[3], after: r[3] + STEP, steering: r[4], axles: axles.map((_, i) => {
            const a = after.slice(1 + 2 * n + 14 * i);
            return { left: d[4 * i], right: d[4 * i + 1], leftSpeed: d[4 * i + 2], rightSpeed: d[4 * i + 3],
                spindleZ: before.slice(4 * i, 4 * i + 2), postZ: before.slice(4 * i + 2, 4 * i + 4),
                spindleZAfter: a.slice(4, 6), rideHeights: a.slice(8, 10), tireRadius: a[11] };
        }) };
    });
    const [limit, rideHeight] = SPECS[c];
    const rig = world.suspensionTestRig(pushrod ? "pushrod" : "platform", axles, steps,
        { limit, rideHeight, compiledQuirks: true });
    near(rig.delay, head[4], `case ${c} delay`);
    for (let i = 0; i < n; i++) {
        const a = head.slice(7 + 15 * i);
        near(rig.offsets[i], a[0], `case ${c} offset`);
        rig.posts[i].flat().forEach((x, k) => near(x, a[8 + k], `case ${c} post`));
    }
    list.forEach((r, j) => {
        const after = r.slice(5 + 8 * n), got = rig.steps[j], what = `case ${c} step ${r[2]}`;
        near(got.steering, after[0], what);
        got.axles.forEach((g, i) => {
            const a = after.slice(1 + 2 * n + 14 * i);
            [...g.inputs].forEach((x, k) => near(x, after[1 + 2 * i + k], what));
            [...g.setpoint, ...g.setpointSpeed].forEach((x, k) => near(x, a[k], what));
            [...g.travel].forEach((x, k) => near(x, a[6 + k], what));
            near(g.rideHeight, a[10], what);
            [...g.terrain].forEach((x, k) => near(x, a[12 + k], what));
        });
        count++;
    });
}
assert.equal(count, 516);

// Rejections: no axles, an unknown kind, a tire radius of zero, steps of another width, more than 64 axles.
const axle = { spindles: [[0, 0.8, 0], [0, -0.8, 0]], tireRadius: 0.4 };
assert.throws(() => world.suspensionTestRig("platform", [], []));
assert.throws(() => world.suspensionTestRig("post", [axle], []));
assert.throws(() => world.suspensionTestRig("platform", [{ ...axle, tireRadius: 0 }], []));
assert.throws(() => world.suspensionTestRig("pushrod", new Array(65).fill(axle), []));
const zeroStep = { time: 0, after: 0.001, steering: 0, axles: [{ left: 0, right: 0, leftSpeed: 0, rightSpeed: 0,
    spindleZ: [0, 0], postZ: [0, 0], spindleZAfter: [0, 0], rideHeights: [0, 0], tireRadius: 0.4 }] };
assert.throws(() => world.suspensionTestRig("platform", [axle], [{ ...zeroStep, time: NaN }]));
// The largest accepted call: 64 axles and the most steps below 2^22 output numbers.
const wide = new Array(64).fill(axle);
const wideStep = { ...zeroStep, axles: new Array(64).fill(zeroStep.axles[0]) };
const most = Math.floor((2 ** 22 - (1 + 7 * 64)) / (1 + 11 * 64));
assert.equal(world.suspensionTestRig("platform", wide, new Array(most).fill(wideStep)).steps.length, most);
assert.throws(() => world.suspensionTestRig("platform", wide, new Array(most + 1).fill(wideStep)));
// The rig file of case 0 and the log text of the compiled ChSuspensionTestRigDriver (a probe of Log).
const spec = world.suspensionRigSpec(await readFile(new URL("../../data/vehicle/hmmwv/suspensionTest/HMMWV_ST_front.json",
    import.meta.url), "utf8"));
assert.deepEqual(spec, { vehicleFile: "hmmwv//vehicle/HMMWV_Vehicle.json", axles: [0], steerings: [0], subchassis: [],
    displacementLimit: 0.15, rideHeight: 0.5 });
assert.throws(() => world.suspensionRigSpec('{"Type": "Rig"}'));
assert.throws(() => world.suspensionRigSpec("x".repeat(2 ** 20 + 1)));
for (const [time, line] of [[0.5, "0.5\t0.333333\t0\t-1e-07\t0.123457\t0\t\n"],
    [123456789, "1.23457e+08\t0.333333\t0\t-1e-07\t0.123457\t0\t\n"], [1e-5, "1e-05\t0.333333\t0\t-1e-07\t0.123457\t0\t\n"]])
    assert.equal(world.suspensionRigLog(time, 1 / 3, [0, 0.123456789], [-1e-7, 0]), line);
assert.throws(() => world.suspensionRigLog(0, 0, [], []));
assert.throws(() => world.suspensionRigLog(0, 0, new Array(65).fill(0), new Array(65).fill(0)));
assert.throws(() => world.suspensionRigLog(NaN, 0, [0], [0]));
assert.ok(memoryBytes() < 96 * 2 ** 20, `${memoryBytes()} bytes`);
console.log(`suspension test rig through Wasm: ${count} steps, largest relative error ${worst.toExponential(3)}`);
