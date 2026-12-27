// car.applyParkingBrake (ChWheeledVehicle::ApplyParkingBrake) through Wasm, against the compiled vehicle table of
// rust/tests/wheeled_parking.rs (wheeled-parking.csv): the JSON HMMWV with the HMMWV_ThreeLinkIRS rear suspension,
// braked while rolling (variant 0) and parked on a slope (variant 1).
// With lagged tire forces the compiled plane row reduces peak Wasm position error from 8.35 mm
// to 0.0878 mm. See wheeled-jacobian.md. Brake state must match exactly.
// Spindle angles on the arm are compared natively. The driver reads the time as a sum of steps.
// Usage: node wheeled_parking.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = [0.000266, 2.52e-05, 1.93e-05, 0.0022, 0.0626, 0.0174, 0.039, 0.034];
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
const rows = (await readFile(new URL("wheeled-parking.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 222);

const worst = new Array(8).fill(0);
let row = 0;
for (const variant of [0, 1]) {
    const system = await createShaftCoupledSystem(module, variant === 0 ? [0, 0, -9.81] : [-0.98, 0, -9.76]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    world.setCompiledQuirks({ revoluteSphericalJacobian: true });
    world.setBbContactSettings({ maxIterations: 150 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
    for (const wheel of car.wheels) {
        world.fitTMeasy(wheel, tire);
        world.setTireForceLag(wheel, true);
    }
    // A brake request that is not a boolean is refused and changes nothing.
    assert.throws(() => car.applyParkingBrake(1), RangeError);
    assert.equal(car.applyParkingBrake(false), false);
    const [steps, release] = variant === 0 ? [2400, 1.8] : [2000, 1.2];
    let phase = 0;
    let parked = false;
    if (variant === 1) {
        parked = car.applyParkingBrake(true);
        phase = 1;
    }
    let time = 0;
    for (let i = 0; i <= steps; ++i) {
        if (i % 20 === 0) {
            const s = car.state();
            const r = [...s.position, s.speed, ...s.spindleOmegas];
            const c = rows[row++];
            assert.deepEqual([variant, i, parked ? 1 : 0], [c[0], c[1], c[13]]);
            for (let k = 0; k < 8; ++k) {
                const error = Math.abs(r[k] - c[k + 3]);
                worst[k] = Math.max(worst[k], error);
                assert.ok(error <= TOLERANCE[k], `column ${k} at ${variant} ${i}: ${r[k]} vs ${c[k + 3]}`);
            }
        }
        if (i === steps) break;
        if (phase === 0 && time >= 1) {
            parked = car.applyParkingBrake(true);
            phase = 1;
        } else if (phase === 1 && time >= release) {
            parked = car.applyParkingBrake(false);
            phase = 2;
        }
        car.synchronize({ throttle: variant === 0 && phase === 0 ? 0.5 : 0 });
        time += 1e-3;
        car.advance(1e-3);
    }
}
// Without a vehicle the export reports nothing; an unknown request is refused.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_parking_brake(1), -1);
    assert.equal(raw.wheeled_sync_parking_brake(2), -1);
}
console.log("wheeled parking largest errors", worst.map(v => v.toPrecision(2)).join(" "));
