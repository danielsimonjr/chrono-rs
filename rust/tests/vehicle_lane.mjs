// Closed-loop HMMWV lane change with engine, automatic shifts and four hub brakes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createClosedLoopDriver, createPowertrain } from "../web/chrono.mjs";
import { vehicleBench, read } from "./common/vehicle_bench.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-lane.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 87);
const dt = .002;
const { system, world, train, rack, base, corners } = await vehicleBench(module, true);

const path = "4 9\n" + [[0, 0], [8, 0], [24, 3.5], [60, 3.5]].map(([x, y]) =>
    [x, y, 0, x - 5, y, 0, x + 5, y, 0].join(" ")).join("\n");
const driver = await createClosedLoopDriver(module, path, {
    targetSpeed: 7.5, lookahead: 5, hold: .002, ramp: .03,
    steeringGains: [.5, .025, .001], speedGains: [.4, .125, .00005],
});
driver.reset(world.referenceFrame(base));
const line = system.addDrivelineJSON(base, corners.slice(2).map(c => c.shaft),
    await read("driveline/HMMWV_Driveline2WD.json"));
const powertrain = await createPowertrain(module, await read("powertrain/HMMWV_EngineSimpleMap.json"),
    await read("powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"));
const front = await read("brake/HMMWV_BrakeSimple_Front.json");
const rear = await read("brake/HMMWV_BrakeSimple_Rear.json");
const brakes = corners.map(({ hub }, i) => world.addSimpleBrake(hub, i < 2 ? front : rear));
const gears = new Set();
const peaks = [0, 0, 0, 0];
let row = 0, lastTorque = 0, minSteer = 0, maxSteer = 0;
for (let step = 1; step <= 3200; step++) {
    const desired = step <= 2000 ? 7.5 : step <= 2400 ? 5.5 : 7;
    driver.setTargetSpeed(desired);
    const { inputs, forwardSpeed, tracking } = driver.advance(world.referenceFrame(base), world.time, dt);
    const drive = powertrain.synchronize(train.state(line.drive).speed, inputs.throttle);
    assert.ok(Math.abs(drive.shaftTorque * drive.ratio - lastTorque) < 1e-10);
    lastTorque = drive.motorTorque;
    gears.add(drive.gear);
    minSteer = Math.min(minSteer, inputs.steering);
    maxSteer = Math.max(maxSteer, inputs.steering);
    world.setSteering(rack.actuator, inputs.steering);
    train.setTorque(line.drive, drive.shaftTorque);
    for (const brake of brakes) world.setBraking(brake, inputs.brake);
    const forces = corners.map(c => world.wheelState(c.wheel).force);
    system.step(dt);
    if (step === 2001) assert.ok(inputs.brake > .7 && inputs.throttle === 0);
    if (step === 2401) assert.ok(inputs.brake === 0 && inputs.throttle > .6);
    if (step > 4 && step % 40 && ![2001, 2002, 2401].includes(step)) continue;
    const chassis = world.state(base);
    const values = [step, world.time, desired, forwardSpeed, inputs.steering, inputs.throttle, inputs.brake,
        ...(tracking?.sentinel ?? [0, 0, 0]), ...(tracking?.target ?? [0, 0, 0]),
        world.steeringState(rack.actuator).displacement,
        ...chassis.position, ...chassis.orientation, ...chassis.velocity, ...chassis.angularVelocity,
        drive.gear, drive.motorSpeed, drive.motorTorque, drive.shaftTorque, train.state(line.drive).speed];
    for (const [i, c] of corners.entries()) {
        const capacity = world.brakeState(brakes[i]).capacity;
        assert.ok(Math.abs(Math.abs(world.driveReaction(brakes[i])) - capacity) < 1e-10);
        values.push(train.state(c.shaft).speed, capacity, ...forces[i]);
    }
    const expected = rows[row++];
    assert.equal(expected.length, 52);
    assert.equal(values.length, expected.length);
    values.forEach((value, i) => {
        const group = i < 14 ? 0 : i < 28 ? 1 : i >= 32 && (i - 32) % 5 >= 2 ? 3 : 2;
        const error = Math.abs(value - expected[i]);
        peaks[group] = Math.max(peaks[group], error);
        assert.ok(error < [1e-9, 1e-9, 1e-6, 1e-4][group],
            `step ${step} field ${i} got ${value} expected ${expected[i]}`);
    });
}
assert.equal(row, rows.length);
assert.deepEqual(gears, new Set([1, 2, 3, 4, 5, 6]));
assert.ok(minSteer < -.15 && maxSteer > .15);
const [x, y] = world.state(base).position;
assert.ok(x > 42 && Math.abs(y - 3.5) < .01);
console.log("Lane change max error in controls, chassis, driveline and tire forces", peaks);
