// MAN 10t with eight bare rims in zero gravity. Opposite speed offsets
// on the two steered axles exercise both sides of the torque bias.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";
import { steeringLaw } from "./steering-law.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const read = path => readFile(process.argv[4] ? join(process.argv[4], path)
    : new URL(basename(path), import.meta.url), "utf8");
const json = await read("MAN/vehicle/MAN_10t_Vehicle_8WD.json");
const manifest = JSON.parse(json);
const parts = Object.create(null);
for (const part of [manifest.Chassis, ...manifest.Axles, ...manifest["Steering Subsystems"], manifest.Driveline]) {
    for (const [key, name] of Object.entries(part)) {
        if (key.endsWith("Input File")) parts[name] ??= await read(name);
    }
}
const sim = await createShaftCoupledSystem(bytes);
const { world, train } = sim;
world.setJointSolver("bb");
const spin = [2, 4, 4, 2, 3, 3, 3, 3];
const car = sim.addXwdVehicle(json, parts, { spin });
const { steering, wheels, line } = car;
assert.deepEqual(car.steeringIndices, [0, 1, null, null]);
assert.deepEqual(car.driven, [0, 1, 2, 3]);
assert.deepEqual(line.axles, car.axles.flatMap(a => a.shafts));
assert.equal(line.bias, 2);

function near(actual, expected, tolerance = 1e-8) {
    assert.ok(Math.abs(actual - expected) < tolerance, `expected ${expected}, got ${actual}`);
}
function advance(scene, input) {
    for (const arm of steering) scene.world.setSteering(arm.actuator, input);
    scene.step(0.0002);
}

const laws = [39, 28.37].map(degrees => steeringLaw(-degrees * Math.PI / 180, 0.0002));
let replay;
const corners = ["1l", "1r", "2l", "2r", "3l", "3r", "4l", "4r"];
console.log(["time_s", "input", "arm1_deg", "arm2_deg", "drive_Nm", "drive_rad_s",
    ...corners.map(c => "wheel" + c + "_rad_s"), ...corners.map(c => "spindle" + c + "_Nm")].join(","));
for (let i = 0; i <= 120; i++) {
    const input = 0.04 * Math.sin(Math.PI * i / 120) ** 2;
    if (i) advance(sim, input), laws.forEach(law => law.step(input));
    if (replay) advance(replay, input);

    // Synchronize at the sample time. These loads act over the next step.
    const command = i < 90 ? 2400 : 0;
    const { speed, torques } = sim.applyXwdDrive(line, command);
    if (replay) replay.applyXwdDrive(line, command);
    if (i === 48) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 3 !== 0) continue;
    const angles = steering.map(a => world.steeringState(a.actuator).displacement * 180 / Math.PI);
    laws.forEach((law, j) => near(angles[j], law.angle * 180 / Math.PI, 1e-7));
    const rates = wheels.map(id => world.wheelState(id).omega);
    const shafts = line.axles.map(id => train.state(id).speed);
    near(speed, shafts.reduce((a, b) => a + b) / 8);
    // Shaft axes oppose wheel spin. Each corner receives 300 N·m on average
    // for 18 ms, accelerating the shaft, spindle and rim together.
    const inertia = 0.4 + 0.4822912 + 0.63;
    near(speed, -3 - 300 * Math.min(world.time, 0.018) / inertia, 1e-4);
    for (let j = 0; j < 8; j += 2) near(torques[j] + torques[j + 1], command / 4);
    if (i === 0) {
        rates.forEach((rate, j) => near(rate, spin[j]));
        assert.deepEqual(torques, [400, 200, 200, 400, 300, 300, 300, 300]);
    }
    if (i >= 90) {
        assert.ok(torques.every(t => t === 0));
        assert.ok(Math.abs(rates[0] - rates[1]) < 0.5);
        assert.ok(Math.abs(rates[2] - rates[3]) < 0.5);
    }
    if (replay) assert.deepEqual(sim.checkpoint(), replay.checkpoint());
    console.log([world.time, input, ...angles, command, speed, ...rates, ...torques]
        .map(value => value.toFixed(10)).join(","));
}
