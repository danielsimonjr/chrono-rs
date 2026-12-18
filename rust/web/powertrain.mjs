// Prescribe a driveshaft speed sweep through all six HMMWV gears, then
// release the throttle and sweep back to rest under engine braking.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPowertrain } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const engine = await readFile(process.argv[3] ?? new URL("HMMWV_EngineSimpleMap.json", import.meta.url), "utf8");
const transmission = await readFile(process.argv[4] ?? new URL("HMMWV_AutomaticTransmissionSimpleMap.json", import.meta.url), "utf8");
const model = await createPowertrain(bytes, engine, transmission);
const maps = JSON.parse(engine), gearbox = JSON.parse(transmission)["Gear Box"];
const ratios = gearbox["Forward Gear Ratios"], bands = gearbox["Shift Points Map RPM"];
const radPerRpm = 2 * Math.PI / 60;
function interpolate(map, rpm) {
    const upper = map.findIndex(([x]) => x >= rpm);
    assert.ok(upper > 0);
    const [x0, y0] = map[upper - 1], [x1, y1] = map[upper];
    return y0 + (rpm - x0) * (y1 - y0) / (x1 - x0);
}
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

let gear = 1, previousRpm = 0, previousTorque = 0;
const shifts = [gear];
console.log("sample,shaft_rpm,throttle,gear,ratio,motor_rpm,motor_Nm,shaft_Nm");
for (let i = 0; i <= 640; i++) {
    const shaftRpm = 10 * Math.min(i, 640 - i);
    const throttle = i <= 320 ? 0.85 : 0;
    const state = model.synchronize(shaftRpm * radPerRpm, throttle);

    // ChPowertrainAssembly exchanges the previous speed and torque before
    // updating either component. Gear selection also uses that previous speed.
    const [down, up] = bands[gear - 1];
    if (gear < ratios.length && previousRpm > up) gear++;
    else if (gear > 1 && previousRpm < down) gear--;
    if (gear !== shifts.at(-1)) shifts.push(gear);
    const ratio = ratios[gear - 1];
    const rpm = Math.min(previousRpm, maps["Maximal Engine Speed RPM"]);
    const torque = throttle * interpolate(maps["Map Full Throttle"], rpm)
        + (1 - throttle) * interpolate(maps["Map Zero Throttle"], rpm);
    assert.equal(state.gear, gear);
    near(state.ratio, ratio);
    near(state.motorSpeed / radPerRpm, shaftRpm / ratio);
    near(state.motorTorque, torque);
    near(state.shaftTorque, previousTorque / ratio);
    console.log([i, shaftRpm, throttle, state.gear, state.ratio, state.motorSpeed / radPerRpm,
        state.motorTorque, state.shaftTorque].map(value => value.toFixed(9)).join(","));
    previousRpm = shaftRpm / ratio;
    previousTorque = torque;
}
assert.deepEqual(shifts, [1, 2, 3, 4, 5, 6, 5, 4, 3, 2, 1]);
