// The JSON HMMWV driven in reverse and forward again by car.setDriveMode (ChAutomaticTransmission::SetDriveMode)
// through Wasm, against the compiled vehicle table of rust/tests/wheeled_reverse.rs (wheeled-reverse.csv), with the
// same declared tolerances: the gear exactly on every row; x 0.02 m, y 3e-3 m, z 2e-4 m, speed 0.05 m/s, spindle
// omegas 1 rad/s, motorshaft 0.5 rad/s, driveshaft 1 rad/s, output torque 60 N m. The driver reads the time as a sum of steps.
// Usage: node wheeled_reverse.mjs [WASM]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const TOLERANCE = [0.02, 3e-3, 2e-4, 0.05, 1, 1, 1, 1, 0, 0.5, 1, 60];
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
const rows = (await readFile(new URL("wheeled-reverse.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number)).map(r => [r[0], ...r.slice(2)]);
assert.equal(rows.length, 101);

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
// An unknown mode is refused and changes nothing.
assert.throws(() => car.setDriveMode("park"), RangeError);
assert.equal(car.state().gear, 1);

const worst = new Array(13).fill(0);
let time = 0;
let phase = 0;
for (let i = 0, row = 0; i <= 2000; ++i) {
    if (i % 20 === 0) {
        const s = car.state();
        const r = [i, ...s.position, s.speed, ...s.spindleOmegas, s.gear, s.motorshaftSpeed, s.driveshaftSpeed,
            s.outputTorque];
        const c = rows[row++];
        assert.equal(r[0], c[0]);
        assert.equal(r[9], c[9], `gear at step ${c[0]}`);
        for (let k = 1; k < 13; ++k) {
            const error = Math.abs(r[k] - c[k]);
            worst[k] = Math.max(worst[k], error);
            if (k !== 9) assert.ok(error <= TOLERANCE[k - 1], `column ${k} at step ${c[0]}: ${r[k]} vs ${c[k]}`);
        }
    }
    if (i === 2000) break;
    if (phase === 0 && time >= 0.3) {
        car.setDriveMode("reverse");
        phase = 1;
    } else if (phase === 1 && time >= 1.2) {
        car.setDriveMode("forward");
        phase = 2;
    }
    car.synchronize({ throttle: phase === 0 ? 0 : 0.5 });
    time += 1e-3;
    car.advance(1e-3);
}
assert.ok(rows.some(r => r[9] === -1) && rows.at(-1)[9] === 1);
// Without a vehicle the export reports nothing.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.wheeled_sync_drive_mode(2), 0);
}
console.log("wheeled reverse largest errors", worst.slice(1).map(v => v.toPrecision(2)).join(" "));
