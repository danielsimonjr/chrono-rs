// MTV 6x4, bare rims in zero gravity. Hold drive torque and steering while
// pulsing the left spindle of the forward axle in the rear tandem.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = path => readFile(process.argv[4] ? join(process.argv[4], path)
    : new URL(basename(path), import.meta.url), "utf8");
const parts = {};
for (const name of ["chassis/FMTV_Chassis", "chassis/MTV_RearChassis", "chassis/MTV_ChassisConnector",
    "chassis/MTV_Balancer", "suspension/FMTV_ToeBarLeafSpringAxle", "suspension/MTV_SolidThreeLinkAxleF",
    "suspension/MTV_SolidThreeLinkAxleR", "wheel/FMTV_Wheel", "brake/FMTV_BrakeShafts",
    "steering/FMTV_RotaryArm", "driveline/FMTV_Driveline4WD"]) {
    const key = "mtv/" + name + ".json";
    parts[key] = await read(key);
}

const sim = await createShaftCoupledSystem(bytes);
const { world, train } = sim;
world.setJointSolver("bb");
const json = await read("mtv/vehicle/MTV_Vehicle_WalkingBeam.json");
// Both rear files give zero X and Z moments. Use the spindle inertia from
// MTV_Solid3LinkAxle1.cpp and MTV_Solid3LinkAxle2.cpp in kg m².
const car = sim.addWalkingBeamVehicle(json, parts, {
    rearSpindleInertia: [0.2700752, 0.4822912, 0.2700752],
});
const { rearChassis, connector, balancer, line } = car;
const [, middle, rear] = car.axles;
const { actuator } = car.steering[0];
assert.deepEqual(car.driven, [1, 2]);
assert.deepEqual(car.steeringIndices, [0, null, null]);
const torque = 600;
train.setTorque(line.drive, torque);

function near(actual, expected, tolerance) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
function advance(scene, input, load) {
    scene.world.setSteering(actuator, input);
    scene.world.applyForce(middle.spindles[0], [0, 0, load]);
    scene.step(0.0002);
}
// Store the initial vehicle axes in the rear body's principal frame. Beam
// pitch is positive when its forward end rises relative to the rear chassis.
const forward = world.directionToLocal(rearChassis.body, [1, 0, 0]);
const up = world.directionToLocal(rearChassis.body, [0, 0, 1]);
const dot = (a, b) => a.reduce((sum, x, j) => sum + x * b[j], 0);
function pitch(id) {
    const x = world.directionToLocal(rearChassis.body, world.directionToWorld(id, [1, 0, 0]));
    return Math.atan2(dot(x, up), dot(x, forward));
}
function springForces(axle, offset) {
    return axle.springs.map((id, side) => {
        // The upper eye follows its own beam, 0.7 m from the pin.
        const eye = world.pointToWorld(balancer.beams[side], [offset, 0, 0.14]);
        const seat = world.pointToWorld(axle.tube, [0, side ? -0.529 : 0.529, 0.1]);
        const spring = world.springState(id);
        near(spring.length, Math.hypot(...eye.map((x, j) => x - seat[j])), 1e-9);
        // In this maneuver the spring stays on its first compression segment.
        assert.ok(spring.length > 0.26 && spring.length < 0.36);
        near(spring.force, 241054 * (0.36 - spring.length), 1e-7);
        return spring.force;
    });
}

const degrees = 180 / Math.PI;
const law = steeringLaw(-22.7 / degrees, 0.0002);
let replay;
console.log("time_s,input,arm_deg,drive_Nm,drive_rad_s,ml_load_N,twist_deg,left_pitch_deg,right_pitch_deg," +
    "ml_spring_N,mr_spring_N,rl_spring_N,rr_spring_N");
for (let i = 0; i <= 120; i++) {
    const input = 0.02 * (1 - Math.cos(Math.PI * Math.min(i, 24) / 24));
    const load = i > 24 && i <= 72 ? 50000 : 0;
    if (i) advance(sim, input, load), law.step(input);
    if (replay) advance(replay, input, load);
    if (i === 48) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 3 !== 0) continue;
    const arm = world.steeringState(actuator).displacement * degrees;
    near(arm, law.angle * degrees, 1e-7);
    const twist = world.torsionState(connector.torsion).angle;
    const [left, right] = balancer.beams.map(pitch);
    assert.ok(Math.max(Math.abs(left), Math.abs(right)) < 0.14);
    const forces = [...springForces(middle, 0.7), ...springForces(rear, -0.7)];
    if (i === 0) forces.forEach(force => near(force, 14463.24, 1e-7));
    if (i === 72) {
        assert.ok(left > 1e-4 && left > Math.abs(right));
        assert.ok(forces[0] > forces[2]);
        assert.ok(car.wheels.slice(2).every(id => world.wheelState(id).omega > 0));
    }
    if (i === 120) {
        // After release the loaded beam keeps rising, the opposite beam
        // tips down slightly and the rear chassis rolls on its connector.
        assert.ok(left > 0.003 && right < -1e-6 && twist > 1e-5);
    }
    if (replay) assert.deepEqual(sim.checkpoint(), replay.checkpoint());
    console.log([world.time, input, arm, torque, train.state(line.drive).speed, load,
        degrees * twist, degrees * left, degrees * right, ...forces].map(x => x.toFixed(10)).join(","));
}
