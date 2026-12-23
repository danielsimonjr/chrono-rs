import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCuriosity } from "../web/chrono.mjs";

// Replays robot-curiosity-step.csv through Wasm: the Curiosity stepped in the air with Update in the loop.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-curiosity-step.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const mesh = name => readFile(new URL(`../../data/robot/curiosity/col/${name}.obj`, import.meta.url), "utf8");
const names = ["curiosity_F_L_arm", "curiosity_F_R_arm", "curiosity_B_L_arm", "curiosity_B_R_arm", "curiosity_balancer",
    "curiosity_bar_L", "curiosity_bar_R"];
const [rockerLeft, rockerRight, bogieLeft, bogieRight, balancer, barLeft, barRight] = await Promise.all(names.map(mesh));
const meshes = { rockerLeft, rockerRight, bogieLeft, bogieRight, balancer, barLeft, barRight };
// Per variant (speed driver, DC motors), as in robot_curiosity_step.rs.
const TOL = [
    { POSITION: 1e-10, VELOCITY: 1.3e-7, ACCELERATION: 1.5e-4, APPLIED: 6e-9, TRACTION: 5.2e-5, SHAFT_LOAD: 1.6e-11 },
    { POSITION: 5e-12, VELOCITY: 3e-10, ACCELERATION: 5e-7, APPLIED: 1e-11, TRACTION: 0, SHAFT_LOAD: 5e-12 },
];
const STEP = 1e-3;
const worst = [0, 0, 0, 0, 0, 0];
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
        ? await createCuriosity(module, meshes, { position: [0, 0, 0.5], drive: "speed", ramp: 0.05, speed: Math.PI })
        : await createCuriosity(module, meshes, { position: [0, 0, 0.5], drive: "dcMotor" });
    if (variant === 1) robot.setStallTorque(450, 1);
    const { POSITION, VELOCITY, ACCELERATION, APPLIED, TRACTION, SHAFT_LOAD } = TOL[variant];
    // The table holds the compiled angle motors, one step late.
    robot.setCompiledQuirks(true);
    for (let step = 0; step < 200; step++) {
        if (step === 50) robot.setSteering(variant === 0 ? 0.25 : -0.125);
        if (step === 100) {
            if (variant === 0) {
                robot.setSteering(1.6, 0);
                robot.setSteering(-0.5, 1);
            } else {
                robot.setSteering(-1.7, 1);
            }
        }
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
            near(3, APPLIED, name, [...w.contactForce, ...w.contactTorque, ...w.appliedForce, ...w.appliedTorque],
                v.slice(4, 16));
            near(4, TRACTION, name, [w.tractionTorque], [v[16]]);
            near(5, SHAFT_LOAD, name, [w.shaftLoad], [v[18]]);
            near(1, VELOCITY, name, [w.shaftSpeed, w.driveRate ?? 0], [v[17], v[20]]);
            near(0, POSITION, name, [w.driveAngle ?? 0], [v[19]]);
            assert.equal(w.driveAngle === null, variant === 1);
            samples++;
        }
        for (const v of rows.filter(r => r[0] === 2 && r[1] === variant && r[2] === step)) {
            const name = `variant ${variant} step ${step} steering motor ${v[3]}`;
            const s = robot.steerMotor(v[3]);
            near(0, POSITION, name, [s.angle], [v[4]]);
            near(1, VELOCITY, name, [s.rate], [v[5]]);
            samples++;
        }
    }
    // Rejections leave the state unchanged.
    const time = robot.time();
    const before = robot.partMotion(0);
    for (const dt of [0, -STEP, NaN, Infinity]) assert.throws(() => robot.step(dt));
    assert.throws(() => robot.partMotion(18));
    assert.throws(() => robot.partMotion(-1));
    assert.throws(() => robot.wheelState(6));
    assert.throws(() => robot.steerMotor(4));
    assert.throws(() => robot.setLifting(0.1));
    assert.equal(robot.time(), time);
    assert.deepEqual(robot.partMotion(0), before);
    robot.step(STEP);
    assert.ok(robot.time() > time);
}
assert.equal(samples, rows.length);

// The back wheels steer the bogie motors (the C++ writes past its four slots); the middle wheels are refused.
{
    const robot = await createCuriosity(module, meshes, { position: [0, 0, 0.5], drive: "dcMotor" });
    robot.setSteering(0.25, 4);
    robot.setSteering(-0.125, 5);
    assert.throws(() => robot.setSteering(0.5, 2));
    assert.throws(() => robot.setSteering(0.5, 3));
    for (let step = 0; step < 300; step++) robot.step(STEP);
    const angles = [0, 1, 2, 3].map(k => robot.steerMotor(k).angle);
    for (const [k, target] of [[0, 0], [1, 0], [2, 0.25], [3, -0.125]])
        assert.ok(Math.abs(angles[k] - target) < 1e-6, `steering motor ${k}: ${angles[k]}`);
}
console.log(`robot-curiosity-step: ${samples} samples, largest errors ${worst.map(e => e.toExponential(2)).join(" ")}`);
