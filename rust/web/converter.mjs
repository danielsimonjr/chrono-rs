// First-gear launch using the active maps, ratio and shaft inertias in
// chrono_models/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.cpp.
// A constant engine torque and a lumped driveshaft load replace the full vehicle.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const train = await createShaftSystem(bytes);
const capacity = [[0, 15], [0.25, 15], [0.5, 15], [0.75, 16], [0.9, 18], [1, 35]];
const torqueRatio = [[0, 2], [0.25, 1.8], [0.5, 1.5], [0.75, 1.15], [1, 1]];
const gear = 0.2, engineTorque = 80, loadInertia = 30;
const impeller = train.addShaft({ inertia: 0.5, speed: 100, torque: engineTorque });
const turbine = train.addShaft({ inertia: 0.3 });
const stator = train.addShaft({ inertia: 10.5, fixed: true });
const drive = train.addShaft({ inertia: 0.5 + loadInertia });
const converter = train.addTorqueConverter(impeller, turbine, stator, capacity, torqueRatio);
train.addGear(turbine, drive, gear);
if (process.argv[3]) await writeFile(process.argv[3], train.checkpoint(), { flag: "wx" });

function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

// Reflect the driveshaft inertia through first gear for a two-speed reference model.
const effectiveInertia = 0.3 + gear ** 2 * (0.5 + loadInertia);
const rpm = 60 / (2 * Math.PI), dt = 0.001;
console.log("time_s,impeller_rpm,turbine_rpm,driveshaft_rpm,speed_ratio,torque_ratio,impeller_Nm,turbine_Nm,stator_Nm,loss_W");
for (let i = 0; i <= 5000; i++) {
    const input = train.state(impeller).speed;
    const output = train.state(turbine).speed;
    const shaft = train.state(drive).speed;
    const state = train.converterState(converter);
    const [a, b, c] = state.torques;
    const r = output / input;
    near(state.speedRatio, r);
    near(shaft, gear * output);
    assert.ok(!state.reverseFlow && !state.wrongDirection && r >= 0 && r < 1);

    // ChShaftsTorqueConverter uses the square of impeller speed divided
    // by capacity factor squared, then multiplies by the torque ratio.
    const k = r <= 0.5 ? 15 : r <= 0.75 ? 13 + 4 * r : r <= 0.9 ? 6 + 40 * r / 3 : 170 * r - 135;
    const tr = r <= 0.25 ? 2 - 0.8 * r : r <= 0.5 ? 2.1 - 1.2 * r : r <= 0.75 ? 2.2 - 1.4 * r : 1.6 - 0.6 * r;
    const pumpLoad = (input / k) ** 2;
    near(a, -pumpLoad);
    near(b, tr * pumpLoad);
    near(a + b + c, 0);
    const loss = -(a * input + b * output);
    assert.ok(loss >= 0);
    if (i % 25 === 0) {
        console.log([i * dt, input * rpm, output * rpm, shaft * rpm, r, -b / a, a, b, c, loss]
            .map(x => x.toFixed(8)).join(","));
    }
    if (i === 5000) {
        assert.ok(r > 0.98 && input * rpm < 2500);
        break;
    }
    train.step(dt);
    near(train.state(impeller).speed, input + dt * (engineTorque - pumpLoad) / 0.5);
    near(train.state(turbine).speed, output + dt * tr * pumpLoad / effectiveInertia);
}
