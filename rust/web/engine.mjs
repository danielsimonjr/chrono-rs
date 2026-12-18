// First-gear launch with the HMMWV engine and torque converter. The transmission
// block is fixed and a lumped driveshaft inertia represents the vehicle load.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createPowertrain, radPerRpm, torque } from "./hmmwv.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const gear = 0.2, loadInertia = 30;
const { train, impeller, turbine, drive, engine, converter } = await createPowertrain(bytes, 0.4, loadInertia);
train.addGear(turbine, drive, gear);
if (process.argv[3]) await writeFile(process.argv[3], train.checkpoint(), { flag: "wx" });

function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

const dt = 0.001;
const reflected = 0.3 + (0.5 + loadInertia) * gear ** 2;
console.log("time_s,throttle,impeller_rpm,turbine_rpm,driveshaft_rpm,drive_Nm,loss_Nm,engine_Nm,speed_ratio,impeller_Nm,turbine_Nm,stator_Nm");
for (let i = 0; i <= 2500; i++) {
    if (i === 1500) train.setThrottle(engine, 0.25);
    const e = train.engineState(engine), c = train.converterState(converter);
    const input = train.state(impeller).speed, output = train.state(turbine).speed;
    const shaft = train.state(drive).speed;
    const rpm = input / radPerRpm;
    const [a, b, statorTorque] = c.torques;
    assert.ok(!e.backward && !c.reverseFlow && !c.wrongDirection);
    near(e.speed, input);
    near(e.throttle, i < 1500 ? 0.4 : 0.25);

    // In this speed band the full-throttle knots are 100 rpm apart.
    // The brake torque is independent of the throttle reduction.
    assert.ok(rpm >= 800 && rpm < 2500);
    const j = Math.floor(rpm / 100) - 7;
    const fraction = (rpm - torque[j][0]) / 100;
    near(e.drive, e.throttle * ((1 - fraction) * torque[j][1] + fraction * torque[j + 1][1]));
    near(e.loss, rpm < 1000 ? -30 - 20 * (rpm - 50) / 950 : -30 - 0.02 * rpm);
    near(e.torque, e.drive + e.loss);
    near(c.speedRatio, output / input);
    near(shaft, gear * output);
    near(a + b + statorTorque, 0);
    assert.ok(a * input + b * output <= 0);
    if (i % 25 === 0) {
        console.log([i * dt, e.throttle, rpm, output / radPerRpm, shaft / radPerRpm,
            e.drive, e.loss, e.torque, c.speedRatio, a, b, statorTorque].map(x => x.toFixed(8)).join(","));
    }
    if (i === 2500) {
        assert.ok(c.speedRatio > 0.97);
        break;
    }
    train.step(dt);
    near(train.state(impeller).speed, input + dt * (e.torque + a) / 1.6);
    near(train.state(turbine).speed, output + dt * b / reflected);
}
