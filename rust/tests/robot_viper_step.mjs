import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createViper } from "../web/chrono.mjs";

// Replays robot-viper-step.csv through Wasm: the Viper stepped in the air with Update in the loop.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-viper-step.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const mesh = name => readFile(new URL(`../../data/robot/viper/col/${name}.obj`, import.meta.url), "utf8");
const names = ["viper_chassis", "viper_wheel", "viper_L_up_sus", "viper_R_up_sus", "viper_L_bt_sus", "viper_R_bt_sus", "viper_L_steer", "viper_R_steer"];
const [chassis, wheel, upperLeft, upperRight, lowerLeft, lowerRight, uprightLeft, uprightRight] = await Promise.all(names.map(mesh));
const meshes = { chassis, wheel, upperLeft, upperRight, lowerLeft, lowerRight, uprightLeft, uprightRight };
// Tolerances of robot_viper_step.rs: the converged C++ BB solve against the Rust BB solve, which stops at a projected
// violation of 1e-10 per row.
const POSITION = 1e-11, VELOCITY = 1e-9, ACCELERATION = 1e-6, TORQUE = 1e-6, SPRING_FORCE = 2e-5;
const STEP = 1e-3;
const worst = [0, 0, 0, 0];
let samples = 0;
const near = (cls, tol, name, a, b) => {
    assert.equal(a.length, b.length, name);
    a.forEach((v, i) => {
        const e = Math.abs(v - b[i]);
        assert.ok(Number.isFinite(e) && e <= tol, `${name} field ${i}: ${v} vs ${b[i]}`);
        worst[cls] = Math.max(worst[cls], e);
    });
};
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;

for (const variant of [0, 1]) {
    const robot = variant === 0
        ? await createViper(module, meshes, { position: [0, 0, 0.5], drive: "speed", ramp: 0.05, speed: Math.PI })
        : await createViper(module, meshes, { position: [0, 0, 0.5], drive: "dcMotor" });
    if (variant === 1) robot.setStallTorque(450, 1);
    // The table holds the compiled angle motors, one step late.
    robot.setCompiledQuirks(true);
    for (let step = 0; step < 200; step++) {
        if (step >= 50) robot.setSteering(variant === 0 ? 0.25 : -0.125);
        if (step >= 100) robot.setLifting(variant === 0 ? 0.0625 : -0.03125);
        robot.step(STEP);
        for (const v of rows.filter(r => r[0] === 0 && r[1] === variant && r[2] === step)) {
            const name = `variant ${variant} step ${step} body ${v[3]}`;
            const m = robot.partMotion(v[3]);
            near(0, POSITION, name, m.position, v.slice(4, 7));
            near(0, POSITION, name, sign(m.rotation, v.slice(7, 11)), v.slice(7, 11));
            near(1, VELOCITY, name, [...m.velocity, ...m.angularVelocity], v.slice(11, 17));
            near(2, ACCELERATION, name, [...m.acceleration, ...m.angularAcceleration], v.slice(23, 29));
            const c = robot.partMotion(v[3], { compiled: true });
            near(2, ACCELERATION, name, [...c.acceleration, ...c.angularAcceleration], v.slice(17, 23));
            samples++;
        }
        for (const v of rows.filter(r => r[0] === 1 && r[1] === variant && r[2] === step)) {
            const name = `variant ${variant} step ${step} wheel ${v[3]}`;
            const w = robot.wheelState(v[3]);
            near(3, TORQUE, name, [...w.contactForce, ...w.contactTorque, ...w.appliedForce, ...w.appliedTorque,
                w.tractionTorque, w.shaftLoad], [...v.slice(4, 17), v[18]]);
            near(1, VELOCITY, name, [w.shaftSpeed, w.driveRate ?? 0], [v[17], v[21]]);
            near(0, POSITION, name, [w.steerAngle, w.driveAngle ?? 0, w.springLength], [v[19], v[20], v[22]]);
            near(3, SPRING_FORCE, name, [w.springForce], [v[23]]);
            assert.equal(w.driveAngle === null, variant === 1);
            assert.equal(robot.steerMotor(v[3]).angle, w.steerAngle);
            samples++;
        }
    }
    // Rejections leave the state unchanged.
    const time = robot.time();
    const before = robot.partMotion(0);
    for (const dt of [0, -STEP, NaN, Infinity]) assert.throws(() => robot.step(dt));
    robot.setLifting(3.5);
    assert.throws(() => robot.step(STEP));
    assert.throws(() => robot.partMotion(21));
    assert.throws(() => robot.partMotion(-1));
    assert.throws(() => robot.wheelState(4));
    assert.throws(() => robot.steerMotor(4));
    assert.throws(() => robot.setCompiledQuirks(1));
    assert.equal(robot.time(), time);
    assert.deepEqual(robot.partMotion(0), before);
    robot.setLifting(0);
    robot.step(STEP);
    assert.ok(robot.time() > time);
}
assert.equal(samples, rows.length);
console.log(`robot-viper-step: ${samples} samples, largest errors ${worst.map(e => e.toExponential(2)).join(" ")}`);
