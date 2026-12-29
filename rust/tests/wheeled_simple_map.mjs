// The JSON Sedan with the simple-map engine and transmission through Wasm, against the same compiled table as
// rust/tests/wheeled_simple_map.rs (wheeled-simple-map.csv): each step of the throttle onset, the upshift and the
// braking onset restarted from the driveshaft speed and the powertrain state of the row before it, with the declared
// bound of 1e-11 relative to the magnitude (at least 1). The driveline receives GetOutputTorque of the row before.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/sedan/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/Sedan_Chassis", "suspension/Sedan_DoubleWishbone", "steering/Sedan_RackPinion",
    "wheel/Sedan_Wheel", "brake/Sedan_BrakeSimple", "driveline/Sedan_Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`sedan/${p}.json`, await read(p)])));
const [manifest, engine, transmission, tire] = await Promise.all([read("vehicle/Sedan_Vehicle"),
    read("powertrain/Sedan_EngineSimpleMap"), read("powertrain/Sedan_AutomaticTransmissionSimpleMap"),
    read("tire/Sedan_TMeasyTire")]);
const table = (await readFile(new URL("wheeled-simple-map.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = table.filter(r => r[0] === 1).map(r => ({
    step: r[1], throttle: r[3], braking: r[4], gear: r[5], motorSpeed: r[6], motorTorque: r[7],
    motorshaftSpeed: r[8], driveshaftTorque: r[9], driveshaftSpeed: r[10],
}));

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world, train } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
// A simple engine can now drive a manual shaft transmission. Reject an invalid transmission atomically.
const shafts = await readFile(new URL("../../data/vehicle/sedan/powertrain/Sedan_ManualTransmissionShafts.json",
    import.meta.url), "utf8");
const empty = system.checkpoint();
const mixed = await createShaftCoupledSystem(module);
assert.ok(mixed.addSyncedWheeledVehicle(manifest, parts, { engine, transmission: shafts }).powertrain);
const invalid = shafts.replace("ManualTransmissionShafts", "UnknownTransmission");
assert.throws(() => system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission: invalid }), RangeError);
assert.deepEqual(system.checkpoint(), empty);
const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
assert.ok(car.powertrain);
for (const wheel of car.wheels) {
    world.fitTMeasy(wheel, tire);
    world.setTireForceLag(wheel, true);
}
assert.deepEqual(car.simplePowertrain(), { gear: 1, motorSpeed: 0, motorTorque: 0, motorshaftSpeed: 0,
    driveshaftTorque: 0, gearRatio: 0.265 });
// A gear that the map does not have is refused with the state unchanged.
assert.throws(() => car.setSimplePowertrainState({ gear: 7, motorSpeed: 0, motorTorque: 0, motorshaftSpeed: 0,
    driveshaftTorque: 0 }), RangeError);
assert.throws(() => car.setSimplePowertrainState({ gear: 1.5, motorSpeed: 0, motorTorque: 0, motorshaftSpeed: 0,
    driveshaftTorque: 0 }), RangeError);
assert.equal(car.simplePowertrain().gear, 1);
const base = system.checkpoint();

const close = (actual, expected, what) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    assert.ok(error <= TOLERANCE, `${what}: ${actual} against ${expected}`);
    return error;
};
let worst = 0, pairs = 0, shifts = 0;
for (let i = 0; i + 1 < rows.length; i++) {
    const [before, after] = [rows[i], rows[i + 1]];
    if (after.step !== before.step + 1) continue;
    system.restore(base);
    train.setShaftMotion(car.driveshaft, { speed: before.driveshaftSpeed });
    car.setSimplePowertrainState(before);
    assert.equal(car.state().outputTorque, before.driveshaftTorque);
    car.synchronize({ throttle: before.throttle, braking: before.braking });
    // ChWheeledVehicle::Synchronize hands the torque of the update before to the driveline.
    assert.equal(train.shaftMotion(car.driveshaft).torque, before.driveshaftTorque, `step ${before.step}`);
    const p = car.simplePowertrain();
    assert.equal(p.gear, after.gear, `step ${before.step}`);
    worst = Math.max(worst, close(p.motorSpeed, after.motorSpeed, "motor speed"),
        close(p.motorTorque, after.motorTorque, "motorshaft torque"),
        close(p.motorshaftSpeed, after.motorshaftSpeed, "motorshaft speed"),
        close(p.driveshaftTorque, after.driveshaftTorque, "driveshaft torque"));
    for (const brake of car.brakes) assert.equal(world.brakeState(brake).modulation, before.braking);
    car.advance(1e-3);
    pairs++;
    shifts += Number(after.gear !== before.gear);
}
assert.equal(pairs, 62);
assert.equal(shifts, 1);
console.log(`wheeled simple map: ${pairs} restarted steps, largest relative error ${worst.toExponential(2)}`);
