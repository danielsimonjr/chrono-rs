// Full-throttle launch from rest with the shaft models used by
// demo_VEH_WheeledJSON.cpp. Replace the HMMWV driveline with an inertial load
// and speed-dependent drag, and measure the torque holding the block fixed.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const engine = await readFile(process.argv[4] ?? new URL("HMMWV_EngineShafts.json", import.meta.url), "utf8");
const transmission = await readFile(process.argv[5] ?? new URL("HMMWV_AutomaticTransmissionShafts.json", import.meta.url), "utf8");
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
const chassis = world.addBody({ fixed: true });
const drive = train.addShaft({ inertia: 30 });
const ids = system.addShaftPowertrain(chassis, drive, engine, transmission);
assert.notEqual(ids.converter, null);
assert.equal(train.engineState(ids.engine).throttle, 0);
train.setThrottle(ids.engine, 1);

const dt = 0.002, rpm = 60 / (2 * Math.PI);
const ratios = [0.2, 0.4, 0.8];
let gear = 1, shiftedAt = 0, replay;
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-7, `expected ${expected}, got ${actual}`);
}
function advance(scene) {
    scene.train.setTorque(drive, -0.2 * scene.train.state(drive).speed);
    scene.step(dt);
}

console.log("time_s,gear,ratio,motor_rpm,turbine_rpm,drive_rpm,engine_Nm,output_Nm,mount_Nm");
for (let i = 1; i <= 2750; i++) {
    const motor = train.state(ids.motor).speed;
    const input = train.state(ids.input).speed;
    const shaft = train.state(drive).speed;
    const engineTorque = train.engineState(ids.engine).torque;
    const [pump, turbine, stator] = train.converterState(ids.converter).torques;
    // The shift decision uses turbine speed and elapsed time at step start.
    if (gear < 3 && input * rpm > 2500 && (i - 1 - shiftedAt) * dt >= 1) {
        gear++;
        shiftedAt = i - 1;
    }
    advance(system);
    if (replay) advance(replay);
    const box = train.transmissionState(ids.transmission);
    const a = train.state(ids.motor).speed, b = train.state(ids.input).speed;
    const out = train.state(drive).speed;
    const mount = system.reaction(ids.coupling);
    assert.equal(box.gear, gear);
    near(box.ratio, ratios[gear - 1]);
    near(box.elapsed, (i - shiftedAt) * dt);
    near(train.state(ids.block).speed, 0);
    near(out, box.ratio * b);

    // The engine and transmission contribute 1.1 and 0.5 kg m² to the
    // motor. Include the gearbox reaction impulse even during a shift.
    near(1.6 * (a - motor), dt * (engineTorque + pump));
    near(0.3 * (b - input), dt * (turbine - box.ratio * box.outputTorque));
    near(30.5 * (out - shaft), dt * (box.outputTorque - 0.2 * shaft));
    // The gearbox reacts on the chassis (ChAutomaticTransmissionShafts.cpp:107), not on the block.
    near(dt * mount, dt * (engineTorque - stator));

    if (i === 500) {
        const checkpoint = system.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(checkpoint);
    }
    if (i % 25 === 0 || (gear > 1 && shiftedAt === i - 1)) {
        if (replay) assert.deepEqual(replay.checkpoint(), system.checkpoint());
        console.log([i * dt, gear, box.ratio, a * rpm, b * rpm, out * rpm, train.engineState(ids.engine).torque,
            box.outputTorque, mount].map(value => value.toFixed(9)).join(","));
    }
}
assert.equal(gear, 3);
