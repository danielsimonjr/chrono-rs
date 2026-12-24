// Full-throttle launch with the three-speed HMMWV automatic transmission.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createPowertrain, radPerRpm } from "./hmmwv.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const loadInertia = 30, dt = 0.001;
const { train, impeller, turbine, drive, stator, engine, converter } =
    await createPowertrain(bytes, 1, loadInertia);
const settings = {
    forward: [0.2, 0.4, 0.8], reverse: -0.1,
    downshift: 1200 * radPerRpm, upshift: 2500 * radPerRpm, latency: 1,
};
const transmission = train.addAutomatic(turbine, drive, stator, settings);
if (process.argv[3]) await writeFile(process.argv[3], train.checkpoint(), { flag: "wx" });

function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

let lastShift = 0, gear = 1;
console.log("time_s,gear,ratio,impeller_rpm,turbine_rpm,driveshaft_rpm,engine_Nm,speed_ratio,output_Nm");
for (let i = 0; i <= 5000; i++) {
    const input = train.state(impeller).speed;
    const output = train.state(turbine).speed;
    const shaft = train.state(drive).speed;
    const e = train.engineState(engine), c = train.converterState(converter);
    const box = train.transmissionState(transmission);
    assert.ok(box.automatic && e.throttle === 1);
    assert.equal(box.gear, gear);
    near(box.elapsed, (i - lastShift) * dt);
    near(box.ratio, settings.forward[gear - 1]);
    near(shaft, box.ratio * output);
    near(c.speedRatio, output / input);
    if (i % 25 === 0) {
        console.log([i * dt, gear, box.ratio, input / radPerRpm, output / radPerRpm, shaft / radPerRpm,
            e.torque, c.speedRatio, box.outputTorque].map(value => value.toFixed(8)).join(","));
    }
    if (i === 5000) break;

    // Predict the next gear from turbine speed before advancing. The
    // upshift threshold applies after one second in the current gear.
    if ((i - lastShift) * dt >= settings.latency && gear < 3 && output > settings.upshift) {
        gear++;
        lastShift = i;
        console.error(`Shift to gear ${gear} at ${(i * dt).toFixed(3)} s, ${(output / radPerRpm).toFixed(1)} rpm`);
    }
    train.step(dt);
    // Check angular impulse on both sides of the gearbox. At a ratio
    // change these impulses also synchronize the shafts to the new gear.
    const impulse = train.transmissionState(transmission).outputTorque * dt;
    near((0.5 + loadInertia) * (train.state(drive).speed - shaft), impulse);
    near(0.3 * (train.state(turbine).speed - output), c.torques[1] * dt - settings.forward[gear - 1] * impulse);
}
assert.equal(gear, 3);
