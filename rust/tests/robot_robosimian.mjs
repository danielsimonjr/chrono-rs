import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRoboSimian } from "../web/chrono.mjs";

// Replays robot-robosimian.csv through Wasm: the parts, links and masses of both assembly variants, and the
// driver setpoints of the SPEED and ANGLE wheel variants over all phases.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-robosimian.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const select = (kind, variant) => rows.filter(r => r[0] === kind && r[1] === variant);
const table = name => readFile(new URL(`../../data/robot/robosimian/actuation/${name}.txt`, import.meta.url), "utf8");
const [start, cycle, stop] = await Promise.all(["driving_start", "driving_cycle", "driving_stop"].map(table));
const turn = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
const mul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
// Frame products and a principal decomposition: closed-form arithmetic. The JS quaternion products of the
// base pose differ from the Rust ones by an ulp, which the frame products carry.
const TOLERANCE = 1e-12;
// Linear interpolation of the tables and backward differences over 5 ms.
const DRIVER_TOLERANCE = 1e-11;
let worst = 0, samples = 0;
const near = (name, a, b, tolerance = TOLERANCE) => {
    assert.equal(a.length, b.length, name);
    a.forEach((v, i) => {
        worst = Math.max(worst, Math.abs(v - b[i]));
        assert.ok(Math.abs(v - b[i]) < tolerance, `${name} field ${i}: ${v} vs ${b[i]}`);
    });
};
const KINDS = ["lock", null, "speedMotor", "angleMotor"];
const variants = [
    { position: [0.25, -0.5, 0.75], rotation: mul(turn([0, 0, 1], 0.75), turn([1, 0, 0], 0.125)), sled: true, wheelMode: "speed" },
    { position: [-1, 2, 0.5], rotation: mul(turn([0, 1, 0], -0.25), turn([0, 0, 1], 2.5)), sled: false, wheelMode: "angle" },
];
for (const [variant, options] of variants.entries()) {
    const robot = await createRoboSimian(module, options);
    const parts = robot.parts(), expected = select(0, variant);
    assert.equal(parts.length, expected.length);
    for (const v of expected) {
        const p = parts[v[2]];
        near(`part ${v[2]}`, [p.mass, ...p.position, ...sign(p.rotation, v.slice(7, 11)), ...p.com, ...p.inertia], v.slice(3));
        samples++;
    }
    const links = robot.links(), joints = select(1, variant);
    assert.equal(links.length, joints.length);
    for (const v of joints) {
        const l = links[v[2]];
        assert.deepEqual([l.kind, l.first, l.second], [KINDS[v[3]], v[4], v[5]]);
        near(`link ${v[2]}`, [...l.position, ...sign(l.rotation, v.slice(9, 13))], v.slice(6, 13));
        samples++;
    }
    const masses = robot.masses();
    near("masses", [variant === 0 ? masses.robot : -1, ...masses.limbs], select(2, variant)[0].slice(2));
    samples++;
}
assert.equal(samples, 166);
const assemblyWorst = worst;

worst = 0;
for (const [variant, wheelMode] of [[2, "speed"], [3, "angle"]]) {
    const robot = await createRoboSimian(module, { position: [0, 0, 1], wheelMode });
    await robot.setDriver({ start, cycle, stop, repeat: true, pose: 1, hold: 0.5 });
    robot.setCompiledQuirks(true);
    for (const v of select(3, variant)) {
        if (v[2] === 700) robot.setPhase("stop");
        const r = robot.update(v[3], 0.005);
        assert.equal(r.phase, ["pose", "hold", "start", "cycle", "stop"][v[4]], `phase at step ${v[2]}`);
        near(`driver ${variant} step ${v[2]}`, r.motors.flatMap(m => m.slice(0, 2)), v.slice(5), DRIVER_TOLERANCE);
        samples++;
    }
}
// Angle wheels where Update returns before it interpolates: past the end of a cycle table that does not repeat
// (variant 10), and in driving mode set before the driver is attached (variant 11).
const short = cycle.split("\n").slice(0, 40).map(l => l + "\n").join("");
for (const variant of [10, 11]) {
    const robot = await createRoboSimian(module, { position: [0, 0, 1], wheelMode: "angle" });
    if (variant === 10) await robot.setDriver({ cycle: short, repeat: false, pose: 0.1, hold: 0.05 });
    else await robot.setDriver({ cycle, repeat: true, pose: 0.1, hold: 0.05, drivingMode: true });
    robot.setCompiledQuirks(true);
    const expected = select(3, variant);
    assert.equal(expected.length, 120);
    for (const v of expected) {
        const r = robot.update(v[3], 0.005);
        assert.equal(r.phase, ["pose", "hold", "start", "cycle", "stop"][v[4]], `phase at step ${v[2]}`);
        near(`driver ${variant} step ${v[2]}`, r.motors.flatMap(m => m.slice(0, 2)), v.slice(5), DRIVER_TOLERANCE);
        samples++;
    }
}
assert.equal(samples, 166 + 1840);

// Free flight: 400 steps without a driver and 400 driven steps. Near the fastest swing of the Pose phase
// (steps 100 to 159) and at the rate jump from Hold to Start (step 301) a second-order term of the motor rows that
// is not isolated leaves up to 7.0e-10 (see robot_robosimian.rs).
const STEP_TOLERANCE = 1e-11;
const SWING_TOLERANCE = 5e-11;
for (const [variant, driven, steps] of [[6, false, 400], [4, true, 400]]) {
    const robot = await createRoboSimian(module, { position: [0.5, -0.25, 1.5], rotation: mul(turn([0, 0, 1], 0.5), turn([0, 1, 0], 0.1)) });
    if (driven) await robot.setDriver({ start, cycle, stop, pose: 0.25, hold: 0.05 });
    const wheels = [11, 21, 31, 41];
    for (const v of select(4, variant).slice(0, steps)) {
        robot.step(1e-3);
        const { time, bodies } = robot.state();
        assert.equal(time, v[3]);
        const c = bodies[0];
        assert.equal(v.length, 61, "every column of the row");
        near(`free ${variant} step ${v[2]}`, [...c.position, ...c.rotation, ...c.velocity, ...c.angularVelocity,
            ...wheels.flatMap(i => bodies[i].com), ...robot.motorAngles().angles.flat()], v.slice(4),
            driven && ((v[2] >= 100 && v[2] < 160) || v[2] === 301) ? SWING_TOLERANCE : STEP_TOLERANCE);
        samples++;
    }
}
assert.equal(samples, 2006 + 800);
{
    // A rejected step keeps the state.
    const robot = await createRoboSimian(module);
    robot.step(1e-3);
    const before = robot.state();
    assert.throws(() => robot.step(0));
    assert.throws(() => robot.step(Number.NaN));
    assert.throws(() => robot.setGravity([0, 0, Number.NaN]));
    assert.throws(() => robot.translate([0, Number.NaN, 0]));
    assert.deepEqual(robot.state(), before);
}

{
    // Translate moves every body by the shift.
    const robot = await createRoboSimian(module);
    const before = robot.state().bodies;
    robot.translate([1, -2, 0.5]);
    robot.state().bodies.forEach((b, i) => near(`translate ${i}`, b.com, before[i].com.map((v, k) => v + [1, -2, 0.5][k])));
}

// Contact material override and default materials, single-precision values widened exactly.
{
    const robot = await createRoboSimian(module, { position: [0, 0, 1] });
    robot.setFrictionCoefficients(0.6, 0.45);
    const fields = [0.9, 0.85, 0.01, 0.02, 0.3, 0.1, 0.2, 1e-5, 2e-5, 3e-5, 4e-5];
    const keys = ["staticFriction", "slidingFriction", "rollingFriction", "spinningFriction", "restitution", "cohesion",
        "dampingf", "compliance", "complianceT", "complianceRoll", "complianceSpin"];
    const input = Object.fromEntries(keys.map((k, i) => [k, fields[i]]));
    const pairs = select(5, 7);
    assert.equal(pairs.length, 56);
    for (const v of pairs) {
        const { material } = robot.overrideContact(v[2] < 0 ? null : v[2], v[3] < 0 ? null : v[3], input);
        assert.deepEqual(keys.map(k => material[k]), v.slice(4), `pair ${v[2]} ${v[3]}`);
        samples++;
    }
    assert.deepEqual(Object.values(robot.defaultContactMaterial("nsc")), select(6, 8)[0].slice(2));
    assert.deepEqual(Object.values(robot.defaultContactMaterial("smc")), select(6, 9)[0].slice(2));
    samples += 2;
    assert.throws(() => robot.setFrictionCoefficients(-1, 0.5));
    assert.throws(() => robot.overrideContact(-2, 0, input));
    assert.throws(() => robot.overrideContact(0, 1, { ...input, cohesion: Number.NaN }));
    assert.equal(robot.overrideContact(null, 1, input).material.slidingFriction, Math.fround(0.6));
}
assert.equal(samples, 2006 + 800 + 58);

// Rejections keep the state.
const robot = await createRoboSimian(module, { wheelMode: "angle" });
assert.throws(() => robot.update(0, 0.01), "no driver");
await robot.setDriver({ start, cycle, stop });
robot.update(0.5, 0.01);
const before = robot.motors();
assert.throws(() => robot.update(Number.NaN, 0.01));
assert.throws(() => robot.update(0.6, 0));
assert.throws(() => robot.activate("FR", 8, 0.6, 1));
assert.throws(() => robot.activate("XX", 0, 0.6, 1));
assert.throws(() => robot.setPhase("walk"));
await assert.rejects(() => robot.setDriver({ cycle: "0 1\n1 2\n" }));
assert.deepEqual(robot.motors(), before);
await assert.rejects(() => createRoboSimian(module, { rotation: [0, 0, 0, 0] }));
await assert.rejects(() => createRoboSimian(module, { wheelMode: "torque" }));

// The largest accepted tables and one line or one byte more, with the Wasm memory read after each call.
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const limited = await createRoboSimian(module);
const lines = n => Array.from({ length: n }, (_, i) => `${i}${" 0".repeat(32)}\n`).join("");
const dense = lines(65536);
await limited.setDriver({ cycle: dense, repeat: false });
limited.update(1e9, 0.01);
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
await assert.rejects(() => limited.setDriver({ cycle: lines(65537) }));
const padded = lines(2) + " ".repeat((16 << 20) - 2 - lines(2).length);
await limited.setDriver({ cycle: padded });
await assert.rejects(() => limited.setDriver({ cycle: padded + " " }));
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
WebAssembly.instantiate = instantiate;
console.log(`RoboSimian: ${samples} samples, largest error ${assemblyWorst.toExponential(2)} (assembly), ` +
    `${worst.toExponential(2)} (driver and free flight), memory ${memory.buffer.byteLength >> 20} MiB`);
