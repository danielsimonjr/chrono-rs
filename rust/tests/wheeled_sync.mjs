// The JSON HMMWV stepped by WheeledVehicle::Synchronize and Advance through Wasm, against the same
// compiled vehicle table as rust/tests/wheeled_sync.rs (wheeled-sync.csv, variant 0). The Pitman idler takes the
// plane-row Jacobian of the compiled ChLinkRevoluteSpherical (setCompiledJacobian). A free run is sensitive to the
// last bit once the vehicle steers, so it is compared until 0.4 s with the declared tolerances of the native test:
// position and rotation 1e-5, speed 1e-3 m/s, spindle omegas 1e-2 rad/s, shaft speeds 2e-2 rad/s, output torque
// 3 N m, the gear on every row and the mass to 1e-12 relative; wheeled_sync.rs compares the whole run by restarting
// from the full state of each row. The driver reads the time as a sum of steps, as ChSystem::GetChTime does.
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
let idlers = 0;
for (let j = 0; j < world.jointCount(); j++) if (world.setCompiledJacobian(j, true)) idlers++;
assert.equal(idlers, 1);
assert.throws(() => world.setCompiledJacobian(world.jointCount(), true), RangeError);
assert.throws(() => world.setCompiledJacobian(0, 1), RangeError);
assert.throws(() => car.synchronize({ throttle: NaN }), RangeError);
assert.throws(() => car.advance(0), RangeError);

const inputs = t => ({
    throttle: t < 0.2 ? 0 : t < 2.2 ? Math.min(1, (t - 0.2) / 0.3) : 0,
    steering: t > 0.4 && t < 1.65 ? 0.6 * Math.sin(2 * Math.PI * (t - 0.4)) : 0,
    braking: t < 2.3 ? 0 : 0.8,
});
const tolerance = column => {
    if (column >= 2 && column <= 8) return 1e-5;
    if (column === 9) return 1e-3;
    if (column >= 10 && column <= 13) return 1e-2;
    if (column >= 15 && column <= 17) return 2e-2;
    if (column === 18) return 3;
    return undefined;
};
const worst = Array(20).fill(0);
let time = 0;
for (let i = 0, row = 0; i <= 400; i++) {
    const s = car.state();
    if (i % 20 === 0) {
        const r = [i, i * 1e-3, ...s.position, ...s.rotation, s.speed, ...s.spindleOmegas, s.gear, s.engineSpeed,
            s.motorshaftSpeed, s.driveshaftSpeed, s.outputTorque, s.mass];
        const c = rows[row++];
        assert.equal(r[0], c[0]);
        assert.equal(r[14], c[14], `gear at step ${i}`);
        assert.ok(Math.abs(r[19] - c[19]) <= 1e-12 * c[19]);
        for (let column = 2; column < 19; column++) {
            const error = Math.abs(r[column] - c[column]);
            worst[column] = Math.max(worst[column], error);
            const limit = tolerance(column);
            if (limit !== undefined) assert.ok(error <= limit, `column ${column} step ${i}: ${r[column]} ${c[column]}`);
        }
    }
    if (i === 400) break;
    car.synchronize(inputs(time));
    time += 1e-3;
    car.advance(1e-3);
}
// The raw exports without a vehicle report nothing and keep the memory bounded.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_state(), 0);
    assert.equal(raw.wheeled_sync_add(0, 0, 0.5, 1, 0, 0, 0, 0), 0);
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
console.log("wheeled sync largest errors until 0.4 s", worst.slice(2, 19).map(v => v.toPrecision(2)).join(" "));
