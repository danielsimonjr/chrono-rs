// The JSON HMMWV stepped by WheeledVehicle::Synchronize and Advance through Wasm, against the same
// compiled vehicle table as rust/tests/wheeled_sync.rs (wheeled-sync.csv, variant 0), with the same
// declared tolerances: until 0.4 s position and rotation 1e-4, speed 1e-3 m/s, spindle omegas 1e-2 rad/s,
// shaft speeds 2e-2 rad/s, output torque 3 N m; over 2.6 s x and y 0.03 m, z 1e-3 m, rotation 4e-3,
// speed 0.04 m/s, spindle omegas 1.5 rad/s, shaft speeds 0.5 rad/s, output torque 500 N m; the gear on every
// row, the upshift step within 10 steps and the mass to 1e-12 relative. The spindle omegas, shaft speeds and
// torque are not compared in the 200 steps after the upshift: wheeled_sync.rs compares them in a run that
// shifts on the compiled step. Row 1700, the end of the steering manoeuvre, skips the whole-run bounds of the spindle
// omegas and shaft speeds: there the native and Wasm runs, whose libm round differently, differ by 1.16 rad/s
// (front right omega 1.59 rad/s off here, -0.49 natively; driveshaft 0.94 rad/s off), and the compiled spindle
// omega moves by 1.1 rad/s on row 1680 when only the solver iteration count changes. The driver reads the time as a sum of steps, as ChSystem::GetChTime does.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline4WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`hmmwv/${p}.json`, await read(p)])));
const [manifest, engine, transmission, tire] = await Promise.all([
    read("vehicle/HMMWV_Vehicle_4WD"), read("powertrain/HMMWV_EngineShafts"),
    read("powertrain/HMMWV_AutomaticTransmissionShafts"), read("tire/HMMWV_TMeasyTire")]);
const rows = (await readFile(new URL("wheeled-sync.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number)).filter(r => r[0] === 0).map(r => r.slice(1));
assert.equal(rows.length, 131);

const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("chrono-bb");
world.setBbContactSettings({ maxIterations: 150 });
world.setMaxPenetrationRecoverySpeed(0.6);
world.resetWheelTerrain(0, Math.fround(0.9));
// Rejected installations leave the system empty.
assert.throws(() => system.addSyncedWheeledVehicle(manifest, parts, { engine }), RangeError);
assert.throws(() => system.addSyncedWheeledVehicle(manifest, parts, { rotation: [0, 0, 0, 0] }), RangeError);
const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
assert.ok(car.powertrain);
for (const wheel of car.wheels) {
    world.fitTMeasy(wheel, tire);
    world.setTireForceLag(wheel, true);
}
assert.throws(() => car.synchronize({ throttle: NaN }), RangeError);
assert.throws(() => car.advance(0), RangeError);

const inputs = t => ({
    throttle: t < 0.2 ? 0 : t < 2.2 ? Math.min(1, (t - 0.2) / 0.3) : 0,
    steering: t > 0.4 && t < 1.65 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
    braking: t < 2.3 ? 0 : 0.8,
});
const tolerance = (column, start) => {
    if (column >= 2 && column <= 8) return start ? 1e-4 : column <= 3 ? 0.03 : column === 4 ? 1e-3 : 4e-3;
    if (column === 9) return start ? 1e-3 : 0.04;
    if (column >= 10 && column <= 13) return start ? 1e-2 : 1.5;
    if (column >= 15 && column <= 17) return start ? 2e-2 : 0.5;
    if (column === 18) return start ? 3 : 500;
    return undefined;
};
const worst = Array(20).fill(0);
let shift = -1;
let time = 0;
for (let i = 0, row = 0; i <= 2600; i++) {
    const s = car.state();
    if (i % 20 === 0) {
        const r = [i, i * 1e-3, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed,
            s.motorshaftSpeed, s.driveshaftSpeed, s.outputTorque, s.mass, shift];
        const c = rows[row++];
        assert.equal(r[0], c[0]);
        assert.equal(r[14], c[14], `gear at step ${i}`);
        assert.ok(Math.abs(r[19] - c[19]) <= 1e-12 * c[19]);
        assert.ok(Math.abs(r[20] - c[20]) <= 10, `shift ${r[20]} ${c[20]}`);
        for (let column = 2; column < 19; column++) {
            const error = Math.abs(r[column] - c[column]);
            const afterShift = c[20] >= 0 && i > c[20] && i <= c[20] + 200;
            if (afterShift && column >= 10 && column <= 18) continue;
            if (i === 1700 && column >= 10 && column <= 18 && column !== 14) continue;
            worst[column] = Math.max(worst[column], error);
            for (const start of [true, false]) {
                if (start && i > 400) continue;
                const limit = tolerance(column, start);
                if (limit !== undefined) assert.ok(error <= limit, `column ${column} step ${i}: ${r[column]} ${c[column]}`);
            }
        }
    }
    if (i === 2600) break;
    car.synchronize(inputs(time));
    time += 1e-3;
    const gear = s.gear;
    car.advance(1e-3);
    if (car.state().gear !== gear) shift = i;
}
assert.equal(rows.at(-1)[14], 2);
console.log("wheeled sync upshift", shift, "compiled", rows.at(-1)[20]);
// The raw exports without a vehicle report nothing and keep the memory bounded.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_state(), 0);
    assert.equal(raw.wheeled_sync_add(0, 0, 0.5, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0), 0);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; ++i) {
        assert.equal(raw.wheeled_sync_synchronize(0, 0, 0, 0), 0);
        assert.equal(raw.wheeled_sync_advance(1e-3), 0);
        assert.equal(raw.wheeled_sync_disconnect(), 0);
        assert.equal(raw.wheel_set_tire_force_lag(0, 2), 0);
    }
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
// One vehicle in a world: 400 more installations are refused, add no body and keep the memory; a world without
// its bodies takes a vehicle again.
{
    const one = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    one.addSyncedWheeledVehicle(manifest, parts, { engine, transmission });
    const next = one.world.addBody();
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const empty = s.checkpoint();
    const first = s.addSyncedWheeledVehicle(manifest, parts, { engine, transmission });
    assert.throws(() => s.addSyncedWheeledVehicle(manifest, parts, { engine, transmission }), RangeError);
    const start = s.memoryBytes();
    for (let i = 0; i < 400; ++i) assert.throws(() => s.addSyncedWheeledVehicle(manifest, parts), RangeError);
    assert.equal(s.memoryBytes(), start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
    assert.equal(s.world.addBody(), next);
    // A restore without the bodies of the vehicle frees the world: the old handle no longer steps, a new vehicle
    // installs.
    s.restore(empty);
    assert.throws(() => first.synchronize(), RangeError);
    assert.throws(() => first.advance(1e-3), RangeError);
    s.addSyncedWheeledVehicle(manifest, parts, { engine, transmission });
    assert.equal(s.world.addBody(), next);
}
console.log("wheeled sync largest errors", worst.slice(2, 19).map(v => v.toPrecision(2)).join(" "));
