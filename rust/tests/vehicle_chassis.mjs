// Replay ChChassis, ChChassisRear and the ChVehicle attitude queries through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleCore } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-chassis.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const core = await createVehicleCore(module);

// Closed-form rigid-body kinematics: 2e-13 absolute; the largest measured
// error is 1.5e-14 (see vehicle_chassis.rs).
const TOLERANCE = 2e-13;
const POINTS = [[0.7, -0.4, 0.3], [-2, 1, -0.5]];
const positive = q => (q[0] < 0 ? q.map(x => -x) : q);
let worst = 0;
function close(actual, expected, what) {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, i) => (worst = Math.max(worst, Math.abs(a - expected[i]))));
    actual.forEach((a, i) => assert.ok(Math.abs(a - expected[i]) <= TOLERANCE, `${what} ${i}: ${a} vs ${expected[i]}`));
}
const states = new Map();
const counts = [0, 0, 0];
for (const r of rows) {
    const yUp = r[1] === 1;
    if (r[0] === 0) {
        const com = { position: r.slice(3, 6), rotation: r.slice(6, 10) };
        const s = core.initializeChassis({ yUp, com, position: r.slice(10, 13), rotation: r.slice(13, 17), speed: r[17] });
        const ref = core.chassisQueries(s, {}, { yUp, point: r.slice(18, 21) });
        const zero = core.chassisQueries(s, {}, { yUp });
        // REF pose (from the zero point), COM pose and velocity, GetPos, GetRot, driver, speeds.
        const refRot = positive(core.chassisQueries(s, {}, { yUp: false }).rotation);
        close([...zero.pointLocation, ...refRot, ...s.com.position, ...positive(s.com.rotation),
            ...s.com.velocity, ...zero.position, ...positive(ref.rotation), ...ref.pointLocation],
            [...r.slice(21, 24), ...positive(r.slice(24, 28)), ...r.slice(28, 31), ...positive(r.slice(31, 35)),
                ...r.slice(35, 38), ...r.slice(38, 41), ...positive(r.slice(41, 45)), ...r.slice(45, 48)], "init");
        const moving = core.chassisQueries(s, { velocity: s.com.velocity }, { yUp });
        close([moving.speed, moving.comSpeed], r.slice(48, 50), "speeds");
        states.set(`${r[1]},${r[2]}`, s);
    } else if (r[0] === 1) {
        const s = states.get(`${r[1]},${r[2]}`);
        const motion = { velocity: r.slice(4, 7), angularVelocity: r.slice(7, 10), acceleration: r.slice(10, 13),
            angularAcceleration: r.slice(13, 16) };
        const out = POINTS.map(point => core.chassisQueries(s, motion, { yUp, point, normal: r.slice(16, 19), drag: [0.5, 2.5, 1.2], compiledQuirks: true }));
        const a = out[0];
        const actual = [...a.linearVelocity, ...a.rates, a.speed, a.comSpeed, ...a.rates, a.turnRate];
        for (const o of out) actual.push(...o.pointLocation, ...o.pointVelocity, ...o.pointAcceleration);
        actual.push(...a.dragForce, 0, 0, 0, 0, 0, 0, a.roll, a.pitch, a.slipAngle, a.terrainRoll, a.terrainPitch);
        close(actual, r.slice(19), `motion ${r.slice(0, 4)}`);
        // The terrain roll and pitch keep the sign of a C++ zero (see vehicle_chassis.rs).
        for (const i of [actual.length - 2, actual.length - 1])
            if (r[19 + i] === 0) assert.ok(Object.is(actual[i], r[19 + i]), `motion ${r.slice(0, 4)} field ${i}: sign of zero`);
    } else {
        const front = states.get(`${r[1]},1`);
        const s = core.initializeRearChassis(front, r.slice(9, 12), r.slice(12, 15),
            { position: r.slice(2, 5), rotation: r.slice(5, 9) });
        const q = core.chassisQueries(s, {}, { yUp: false });
        close([...q.position, ...positive(q.rotation), ...s.com.position, ...s.com.velocity],
            [...r.slice(15, 18), ...positive(r.slice(18, 22)), ...r.slice(22, 25), ...r.slice(25, 28)], "rear");
    }
    counts[r[0]]++;
}
assert.deepEqual(counts, [8, 32, 2]);

// Rejections.
const s = states.get("0,0");
assert.throws(() => core.initializeChassis({ com: { position: [0, 0, 0], rotation: [0, 0, 0, 0] }, position: [0, 0, 0], rotation: [1, 0, 0, 0] }), RangeError);
assert.throws(() => core.initializeChassis({ com: { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, position: [NaN, 0, 0], rotation: [1, 0, 0, 0] }), RangeError);
assert.throws(() => core.chassisQueries(s, { velocity: [Infinity, 0, 0] }), RangeError);
assert.throws(() => core.chassisQueries(s, {}, { drag: [1, NaN, 1] }), RangeError);
assert.throws(() => core.initializeRearChassis(s, [0, 0], [0, 0, 0], { position: [0, 0, 0], rotation: [1, 0, 0, 0] }), RangeError);
assert.ok(core.chassisQueries(s, {}, { drag: [0.5, 2, 1.2] }).dragForce[0] === 0);
// A level vehicle yawed 0.5 rad about the world vertical: the attitude angles are
// those of the ISO world in a Y-up world too, and C++ gives a roll of -π/2 there.
{
    const yaw = [Math.cos(0.25), 0, Math.sin(0.25), 0];
    const level = core.initializeChassis({ yUp: true, com: { position: [0, 0, 0], rotation: [1, 0, 0, 0] },
        position: [1, 2, 3], rotation: yaw, speed: 1 });
    const q = core.chassisQueries(level, {}, { yUp: true });
    assert.ok(Math.abs(q.roll) < 1e-15 && Math.abs(q.pitch) < 1e-15 && Math.abs(q.yaw - 0.5) < 1e-15, `${q.roll} ${q.pitch} ${q.yaw}`);
    const c = core.chassisQueries(level, {}, { yUp: true, compiledQuirks: true });
    assert.ok(Math.abs(c.roll + Math.PI / 2) < 1e-15, `${c.roll}`);
}
console.log(`vehicle-chassis: largest error ${worst}`);
