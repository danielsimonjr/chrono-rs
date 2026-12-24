// car.relocate (ChVehicle::Relocate) through Wasm, against the compiled vehicle table of rust/tests/wheeled_relocate.rs
// (wheeled-relocate.csv), with the same declared tolerances: x and y 1e-3 m, z 5e-4 m, quaternion 1e-3, speed
// 5e-3 m/s, spindle omegas 1 rad/s front and 0.1 rad/s rear; the row after the relocation puts the reference frame
// exactly on (10, -5). The driver reads the time as a sum of steps.
// Usage: node wheeled_relocate.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = [1e-3, 1e-3, 5e-4, 1e-3, 1e-3, 1e-3, 1e-3, 5e-3, 1, 1, 0.1, 0.1];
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
const rows = (await readFile(new URL("wheeled-relocate.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 77);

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
// The Pitman idler takes the plane-row Jacobian of the compiled ChLinkRevoluteSpherical (see wheeled_sync.mjs).
let idlers = 0;
for (let j = 0; j < world.jointCount(); j++) if (world.setCompiledJacobian(j, true)) idlers++;
assert.equal(idlers, 1);
// Values that are not finite are refused and change nothing.
const start = car.state();
assert.throws(() => car.relocate([NaN, 0], 0), RangeError);
assert.throws(() => car.relocate([0, 0], Infinity), RangeError);
assert.deepEqual(car.state(), start);

const worst = new Array(12).fill(0);
let row = 0;
const compare = step => {
    const s = car.state();
    const r = [...s.position, ...s.rotation, s.speed, ...s.spindleOmegas];
    const c = rows[row++];
    assert.equal(c[0], step);
    for (let k = 0; k < 12; ++k) {
        const error = Math.abs(r[k] - c[k + 2]);
        worst[k] = Math.max(worst[k], error);
        assert.ok(error <= TOLERANCE[k], `column ${k} at ${step}: ${r[k]} vs ${c[k + 2]}`);
    }
    return r;
};
let time = 0;
let moved = false;
for (let i = 0; i <= 1500; ++i) {
    if (i % 20 === 0) compare(i);
    if (i === 1500) break;
    if (!moved && time >= 0.8) {
        car.relocate([10, -5], 1);
        moved = true;
        const r = compare(-1);
        assert.deepEqual(r.slice(0, 2), [10, -5]);
    }
    car.synchronize({ throttle: 0.5, steering: time >= 0.3 ? 0.3 : 0 });
    time += 1e-3;
    car.advance(1e-3);
}
// Without a vehicle the export reports nothing.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_relocate(0, 0, 0), 0);
}
console.log("wheeled relocate largest errors", worst.map(v => v.toPrecision(2)).join(" "));
