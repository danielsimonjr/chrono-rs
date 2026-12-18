// Geometry and loading from src/demos/mbs/demo_MBS_hydraulic_crane.cpp.
// A shorter valve cycle lifts and lowers the payload on a 1 m boom.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const g = 9.8, boomMass = 500, payloadMass = 100, suspension = 0.3;
const world = await createSystem(bytes, [0, 0, -g]);
const initialAngle = Math.PI / 6;
const x = Math.cos(initialAngle), z = Math.sin(initialAngle);
const ground = world.addBody({ fixed: true });
const boom = world.addBody({ mass: boomMass, position: [x / 2, 0, z / 2] });
const payload = world.addBody({ mass: payloadMass, position: [x, 0, z - suspension] });
world.setOrientation(boom, [Math.cos(initialAngle / 2), 0, -Math.sin(initialAngle / 2), 0]);
world.setInertia(boom, [1, boomMass / 12, boomMass / 12]);
world.setInertia(payload, [1, 1, 1]);
world.addRevolute(ground, boom, [0, 0, 0], [0, 1, 0]);
world.addSpherical(boom, payload, [x, 0, z]);
const actuator = world.addHydraulic(ground, boom, {
    anchorA: [x, 0, 0], anchorB: [0, 0, 0],
    cylinder: { lengths: [0.221, 0.221] }, pressure: [4.163e6, 3.461e6, 0],
});

const dt = 0.0002, reversal = 1500, steps = 3000;
let maxGap = 0, maxStrokeError = 0, maxSpeedError = 0, maxSpoolError = 0;
let raisedHeight, finalHeight, expectedSpool = 0;
let angularImpulse = 0, maxMomentumError = 0;
function momentumY(body, mass, inertia) {
    const { position: [px, , pz], velocity: [vx, , vz], angularVelocity } = body;
    return mass * (pz * vx - px * vz) + inertia * angularVelocity[1];
}
console.log("time_s,command,spool,boom_rad,payload_z_m,stroke_m,speed_m_s,force_N,piston_Pa,rod_Pa,joint_gap_m");
for (let i = 0; i <= steps; i++) {
    const command = i < reversal ? 0.6 : -0.6;
    if (i === 0 || i === reversal) world.setHydraulicCommand(actuator, command);
    const { spool, pressure, force, speed, stroke } = world.hydraulicState(actuator);
    const arm = world.state(boom), ball = world.state(payload);
    const { position: [bx, , bz], velocity: [vx, , vz] } = arm;
    const height = ball.position[2];
    const momentum = momentumY(arm, boomMass, boomMass / 12) + momentumY(ball, payloadMass, 1);
    maxMomentumError = Math.max(maxMomentumError, Math.abs(momentum - angularImpulse));
    // Independent length and speed from the boom center relative to the
    // fixed ground pin. The cylinder starts at exactly half a meter.
    const length = Math.hypot(bx - x, bz);
    const rate = ((bx - x) * vx + bz * vz) / length;
    maxStrokeError = Math.max(maxStrokeError, Math.abs(stroke - (length - 0.5)));
    maxSpeedError = Math.max(maxSpeedError, Math.abs(speed - rate));
    maxSpoolError = Math.max(maxSpoolError, Math.abs(spool - expectedSpool));
    const pivot = world.pointToWorld(boom, [-0.5, 0, 0]);
    const tip = world.pointToWorld(boom, [0.5, 0, 0]);
    const hook = world.pointToWorld(payload, [0, 0, suspension]);
    const gap = Math.max(Math.hypot(...pivot), Math.hypot(...tip.map((value, k) => value - hook[k])));
    maxGap = Math.max(maxGap, gap);
    if (i === reversal) raisedHeight = height;
    if (i % 10 === 0) {
        console.log([world.time, command, spool, Math.atan2(bz, bx), height, stroke, speed,
            force, pressure[0], pressure[1], gap].join(","));
    }
    if (i === steps) {
        finalHeight = height;
        break;
    }
    // About the hinge the joint reactions contribute no net Y moment.
    const gravityTorque = g * (boomMass * bx + payloadMass * ball.position[0]);
    angularImpulse += dt * (gravityTorque - force * bz * x / length);
    world.step(dt);
    expectedSpool = command + (expectedSpool - command) * Math.exp(-2 * Math.PI * 35 * dt);
}
console.error(JSON.stringify({ raisedHeight, finalHeight, maxGap, maxStrokeError, maxSpeedError,
    maxSpoolError, maxMomentumError }));
if (!(raisedHeight > z - suspension + 0.01 && finalHeight < raisedHeight - 0.01
    && maxGap < 1e-7 && maxStrokeError < 1e-9 && maxSpeedError < 1e-9 && maxSpoolError < 1e-7
    && maxMomentumError < 1e-6)) {
    throw new Error("Crane travel, momentum, joint alignment or actuator feedback outside tolerance");
}
