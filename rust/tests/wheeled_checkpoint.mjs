// A checkpoint of the shaft-coupled system with a synced wheeled vehicle (system.checkpoint, restore) holds the
// vehicle state that the world and the train do not: drive mode, parking brake, chassis loads and disconnect. A
// restored vehicle continues bit for bit: the HMMWV with the HMMWV_ThreeLinkIRS rear suspension, in reverse, parked,
// with a drag load and an external load, is saved; a detour changes each of these; the restore then gives the same
// checkpoint bytes after 150 steps as the run without the detour. Usage: node wheeled_checkpoint.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}.json`, import.meta.url), "utf8");
const PARTS = ["chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm", "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_ThreeLinkIRS", "wheel/HMMWV_Wheel", "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear", "driveline/HMMWV_Driveline4WD"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [`hmmwv/${p}.json`, await read(p)])));
const [shipped, engine, transmission, tire] = await Promise.all([
    read("vehicle/HMMWV_Vehicle_4WD"), read("powertrain/HMMWV_EngineShafts"),
    read("powertrain/HMMWV_AutomaticTransmissionShafts"), read("tire/HMMWV_TMeasyTire")]);
const manifest = shipped.replace("hmmwv/suspension/HMMWV_DoubleWishboneRear.json",
    "hmmwv/suspension/HMMWV_ThreeLinkIRS.json");

async function scene() {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: 150 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
    for (const wheel of car.wheels) {
        world.fitTMeasy(wheel, tire);
        world.setTireForceLag(wheel, true);
    }
    return { system, car };
}
const run = (car, steps, throttle) => {
    for (let i = 0; i < steps; ++i) {
        car.synchronize({ throttle, steering: 0.2 });
        car.advance(1e-3);
    }
};
const same = (a, b) => a.length === b.length && a.every((v, k) => v === b[k]);

const { system, car } = await scene();
run(car, 200, 0.5);
car.setDriveMode("reverse");
car.setAerodynamicDrag(0.5, 5, 1.2);
car.addExternalLoad({ name: "côté", force: [0, 300, 0], point: [0.5, 0, 0.2], torque: [0, 0, 40] });
assert.equal(car.applyParkingBrake(true), true);
run(car, 30, 0.3);
const saved = system.checkpoint();
run(car, 150, 0.3);
const reference = system.checkpoint();
const state = car.state();

// Detour: release the brake, go forward, add a load, and step; the restore takes all of it back.
system.restore(saved);
assert.equal(car.externalLoadName(0), "Chassis_drag");
assert.equal(car.externalLoadName(1), "côté");
assert.throws(() => car.externalLoadName(2), RangeError);
assert.equal(car.applyParkingBrake(false), false);
car.setDriveMode("forward");
car.addExternalLoad({ force: [1000, 0, 0] });
car.disconnectDriveline();
assert.deepEqual([car.driveMode(), car.parkingBrake(), car.isDrivelineDisconnected()], ["forward", false, true]);
run(car, 40, 0.8);
system.restore(saved);
assert.equal(car.externalLoadName(0), "Chassis_drag");
assert.equal(car.externalLoadName(1), "côté");
assert.throws(() => car.externalLoadName(2), RangeError);
run(car, 150, 0.3);
assert.ok(same(system.checkpoint(), reference), "the restored vehicle departs from the saved run");
assert.deepEqual(car.state(), state);
assert.deepEqual([car.driveMode(), car.parkingBrake(), car.isDrivelineDisconnected()], ["reverse", true, false]);
// The restored flags act as before the detour: the brake is on, reverse is kept, a second load index follows.
assert.equal(car.applyParkingBrake(true), true);
assert.equal(car.applyParkingBrake(false), false);
car.setDriveMode("reverse");
car.setExternalLoad(1, {});
assert.equal(car.externalLoadName(1), "côté");
assert.throws(() => car.addExternalLoad({ name: "é".repeat(2049) }), RangeError);
assert.equal(car.addExternalLoad({ force: [1, 0, 0] }), 2);
assert.equal(car.externalLoadName(2), "");

// A vehicle checkpoint needs the same installation: another instance without it refuses and keeps its world.
{
    const other = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    other.world.addBody();
    const before = other.checkpoint();
    assert.throws(() => other.restore(saved), RangeError);
    assert.ok(same(other.checkpoint(), before));
}
// A checkpoint without the vehicle state leaves no vehicle, as before.
{
    const { system: s, car: c } = await scene();
    const bytes = s.checkpoint();
    s.restore(bytes);
    run(c, 1, 0);
    const fresh = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const empty = fresh.checkpoint();
    const g = await scene();
    g.system.restore(empty);
    assert.throws(() => g.car.synchronize(), RangeError);
    assert.throws(() => g.car.driveMode(), RangeError);
    assert.throws(() => g.car.parkingBrake(), RangeError);
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_flags(), -1);
}
console.log("wheeled checkpoint: restored run identical");
