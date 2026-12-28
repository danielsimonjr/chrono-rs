// car.lockAxleDifferential, car.lockCentralDifferential and car.disconnectDriveline (ChWheeledVehicle::
// LockAxleDifferential, LockCentralDifferential and DisconnectDriveline) through Wasm, against the compiled vehicle
// table of rust/tests/wheeled_difflock.rs (wheeled-difflock.csv), with the same tolerances (TOLERANCE). The driver reads the time as a sum of steps.
// Usage: node wheeled_difflock.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = [2e-9, 3e-9, 5e-10, 1.5e-8, 4e-7, 2.6e-7, 5e-8, 5e-8, 1.4e-9, 8e-8];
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
const rows = (await readFile(new URL("wheeled-difflock.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 202);

// Test the JS selectors separately from the C++ trajectory. Checkpoint bytes include
// every clutch, so an invalid call cannot silently change another axle or all axles.
{
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
    const unlocked = system.checkpoint();
    car.lockAxleDifferential(0, true);
    car.lockAxleDifferential(1, true);
    car.lockCentralDifferential(true);
    const all = system.checkpoint();
    assert.notDeepEqual(all, unlocked);
    for (const locked of [false, true]) {
        car.lockAxleDifferential(-1, locked);
        car.lockCentralDifferential(locked, -1);
        const expected = locked ? all : unlocked;
        assert.deepEqual(system.checkpoint(), expected);
        for (const index of [0x80000000, 0xffffffff, 0x100000000, 0x100000001]) {
            assert.throws(() => car.lockAxleDifferential(index, !locked), RangeError);
            assert.deepEqual(system.checkpoint(), expected);
            assert.throws(() => car.lockCentralDifferential(!locked, index), RangeError);
            assert.deepEqual(system.checkpoint(), expected);
        }
    }
}

const EVENTS = [
    [car => car.lockAxleDifferential(1, true), car => car.lockCentralDifferential(true),
        car => car.lockAxleDifferential(-1, true),
        car => { car.lockAxleDifferential(-1, false); car.lockCentralDifferential(false); }],
    [car => car.disconnectDriveline(), car => car.lockAxleDifferential(-1, true),
        car => car.lockCentralDifferential(true), () => {}],
];
const worst = new Array(10).fill(0);
let row = 0;
for (const variant of [0, 1]) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 4096 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    // The compiled terms of the vehicle without contacts, as in wheeled_sync.mjs.
    world.setCompiledQuirks({ revoluteSphericalJacobian: true });
    world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
    car.setBrakeLag(true);
    car.setPowertrainLag(true);
    for (const wheel of car.wheels) {
        world.fitTMeasy(wheel, tire);
        world.setTireForceLag(wheel, true);
    }
    // An axle that is not driven and malformed arguments are refused.
    assert.throws(() => car.lockAxleDifferential(2, true), RangeError);
    assert.throws(() => car.lockAxleDifferential(0.5, true), RangeError);
    assert.throws(() => car.lockCentralDifferential(1), RangeError);
    assert.throws(() => car.lockCentralDifferential(true, -2), RangeError);
    assert.throws(() => car.lockCentralDifferential(true, 0.5), RangeError);
    let time = 0;
    let phase = 0;
    for (let i = 0; i <= 600; ++i) {
        if (i % 6 === 0) {
            const s = car.state();
            const r = [...s.position, s.speed, ...s.spindleOmegas, s.motorshaftSpeed, s.driveshaftSpeed];
            const c = rows[row++];
            assert.deepEqual([variant, i], [c[0], c[1]]);
            for (let k = 0; k < 10; ++k) {
                const error = Math.abs(r[k] - c[k + 3]);
                worst[k] = Math.max(worst[k], error);
                assert.ok(error <= TOLERANCE[k], `column ${k} at ${variant} ${i}: ${r[k]} vs ${c[k + 3]}`);
            }
        }
        if (i === 600) break;
        if (phase < 4 && time >= [0.2, 0.3, 0.4, 0.5][phase]) EVENTS[variant][phase++](car);
        car.synchronize({ throttle: 0.5, steering: time >= 0.1 ? Math.min(0.5, 2.5 * (time - 0.1)) : 0 });
        time += 1e-3;
        car.advance(1e-3);
    }
}
// Without a vehicle the export reports nothing; unknown flags are refused.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_lock_differential(0, -1, 1), 0);
    assert.equal(raw.wheeled_sync_lock_differential(2, 0, 1), 0);
}
console.log("wheeled difflock largest errors", worst.map(v => v.toPrecision(2)).join(" "));
