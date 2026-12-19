// RoboSimian shoulder servo. Move against gravity, then let static friction
// hold the joint under a small disturbance while compensating for gravity.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("rs.urdf", import.meta.url), "utf8");
const robot = await parseUrdf(bytes, text);
const shoulder = "limb1_joint2";
const joint = robot.joints.get(shoulder);
const dt = 0.01, travel = 0.4, duration = 2;
const omega = Math.PI / duration;
const gains = { position: 100, velocity: 20 };
function reference(t) {
    if (t >= duration) return { angle: travel, speed: 0, acceleration: 0 };
    return {
        angle: 0.5 * travel * (1 - Math.cos(omega * t)),
        speed: 0.5 * travel * omega * Math.sin(omega * t),
        acceleration: 0.5 * travel * omega ** 2 * Math.cos(omega * t),
    };
}

// Start 0.01 rad behind the trajectory to exercise position feedback.
let position = new Map([[shoulder, -0.01]]), velocity = new Map([[shoulder, 0]]);
let peakSpeed = 0, otherDrift = 0, trackingError = 0, holdDrift = 0, heldAngle;
console.log("time_s,phase,target_rad,angle_rad,target_rad_s,speed_rad_s,applied_Nm");
for (let i = 0; i < 300; i++) {
    const time = i * dt;
    const state = robot.forward(position);
    const angle = position.get(shoulder), speed = velocity.get(shoulder);
    const target = reference(time);
    const hold = time >= 2.6;
    const command = hold ? 0 : target.acceleration
        + gains.position * (target.angle - angle)
        + gains.velocity * (target.speed - speed);
    // Inverse dynamics supplies gravity and inertial torques on all axes.
    const acceleration = new Map([[shoulder, command]]);
    const effort = state.inverseDynamics({ velocity, acceleration });
    // The integrator evaluates friction at the new velocity. During the
    // hold, replace that compensation with half the breakaway torque.
    const predicted = speed + dt * command;
    const extra = hold ? 0.5 * joint.friction
        : joint.damping * predicted + joint.friction * Math.sign(predicted);
    effort.set(shoulder, effort.get(shoulder) + extra);
    const next = state.step(dt, { velocity, effort });
    position = next.position;
    velocity = next.velocity;
    const endTime = (i + 1) * dt;
    const expected = reference(endTime);
    const actual = position.get(shoulder), rate = velocity.get(shoulder);
    peakSpeed = Math.max(peakSpeed, Math.abs(rate));
    if (endTime >= 0.5) trackingError = Math.max(trackingError, Math.abs(actual - expected.angle));
    if (hold) {
        heldAngle ??= angle;
        holdDrift = Math.max(holdDrift, Math.abs(actual - heldAngle));
    }
    for (const [name, value] of position) {
        if (name !== shoulder) otherDrift = Math.max(otherDrift, Math.abs(value));
    }
    console.log([endTime, hold ? "hold" : "servo", expected.angle, actual,
        expected.speed, rate, effort.get(shoulder)].join(","));
}
console.error(JSON.stringify({ peakSpeed, trackingError, holdDrift, otherDrift }));
if (!(peakSpeed <= joint.velocity && trackingError < 0.002 && holdDrift < 1e-7
    && otherDrift < 1e-7 && Math.abs(velocity.get(shoulder)) < 1e-7)) {
    throw new Error("RoboSimian tracking or static holding error exceeded tolerance");
}
