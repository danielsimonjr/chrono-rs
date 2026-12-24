// Three MacPherson axles in zero gravity. Drive the first two through a
// 4WD shaft driveline and let the third pair of bare rims spin freely.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = path => readFile(process.argv[4] ? join(process.argv[4], path)
    : new URL(basename(path), import.meta.url), "utf8");
const parts = {};
for (const name of ["chassis/Chassis", "suspension/MacPhersonStrut", "wheel/WheelSimple",
    "brake/BrakeSimple", "steering/PitmanArm", "driveline/Driveline4WD"]) {
    const key = "generic/" + name + ".json";
    parts[key] = await read(key);
}
const sim = await createShaftCoupledSystem(bytes);
const { world, train } = sim;
world.setJointSolver("bb");
const car = sim.addMultiAxleVehicle(await read("generic/vehicle/Vehicle_ThreeAxles.json"), parts);
assert.deepEqual(car.driven, [0, 1]);
assert.deepEqual(car.steeringIndices, [0, null, null]);
assert.equal(car.wheels.length, 6);
const [front, middle, rear] = car.axles.map(a => world.state(a.spindles[0]).position[0]);
assert.ok(Math.abs(front - middle - 3) < 1e-9 && Math.abs(middle - rear - 1.5) < 1e-9);
assert.ok(Math.abs(front - (middle + rear) / 2 - car.wheelbase) < 1e-9);
const { actuator } = car.steering[0];

function advance(scene, i, input) {
    scene.world.setSteering(actuator, input);
    if (i === 1 || i === 91) scene.train.setTorque(car.line.drive, i === 1 ? 440 : 0);
    scene.step(0.00025);
}

const law = steeringLaw(-30 * Math.PI / 180, 0.00025);
let replay;
console.log("time_s,input,pitman_deg,drive_Nm,drive_rad_s,fl_rad_s,fr_rad_s,ml_rad_s,mr_rad_s," +
    "rl_rad_s,rr_rad_s,fl_Nm,fr_Nm,ml_Nm,mr_Nm");
for (let i = 0; i <= 120; i++) {
    const input = 0.06 * Math.sin(Math.PI * i / 120) ** 2;
    if (i) advance(sim, i, input), law.step(input);
    if (replay) advance(replay, i, input);
    if (i === 48) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 3 !== 0) continue;
    const angle = world.steeringState(actuator).displacement * 180 / Math.PI;
    assert.ok(Math.abs(angle - law.angle * 180 / Math.PI) < 1e-7);
    const speeds = car.wheels.map(id => world.wheelState(id).omega);
    const torques = i ? sim.drivelineSpindleTorques(car.line) : [0, 0, 0, 0];
    assert.equal(torques.length, 4);
    if (i === 90) {
        assert.ok(speeds.slice(0, 4).every(v => v > 1));
        assert.ok(torques.every(t => t > 40 && t < 45));
    }
    assert.ok(speeds.slice(4).every(v => Math.abs(v) < 1e-5));
    if (replay) assert.deepEqual(sim.checkpoint(), replay.checkpoint());
    const torque = i > 0 && i <= 90 ? 440 : 0;
    console.log([world.time, input, angle, torque, train.state(car.line.drive).speed, ...speeds, ...torques]
        .map(v => v.toFixed(10)).join(","));
}
