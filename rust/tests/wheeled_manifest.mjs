// WheeledVehicle manifests with a Powertrain object and axle Tire Input File keys through Wasm
// (addSyncedWheeledVehicle with createPowertrain and createTires), as rust/tests/wheeled_manifest.rs: the vehicle of
// wheeled-sedan-manifest.json steps exactly as the one composed by hand from the same parts, the keys are ignored
// without the options, and invalid combinations are refused with the system unchanged.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/${file}`, import.meta.url), "utf8");
const PARTS = ["sedan/chassis/Sedan_Chassis.json", "sedan/suspension/Sedan_DoubleWishbone.json",
    "sedan/steering/Sedan_RackPinion.json", "sedan/wheel/Sedan_Wheel.json", "sedan/brake/Sedan_BrakeSimple.json",
    "sedan/driveline/Sedan_Driveline2WD.json", "sedan/powertrain/Sedan_EngineSimpleMap.json",
    "sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json", "sedan/tire/Sedan_TMeasyTire.json"];
const parts = Object.fromEntries(await Promise.all(PARTS.map(async p => [p, await read(p)])));
const manifest = await readFile(new URL("wheeled-sedan-manifest.json", import.meta.url), "utf8");
const plain = await read("sedan/vehicle/Sedan_Vehicle.json");

async function system() {
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    s.world.resetWheelTerrain(0, Math.fround(0.9));
    return s;
}
const run = (s, car) => {
    for (let k = 0; k < 300; k++) {
        car.synchronize({ throttle: k < 100 ? 0 : 0.3 });
        car.advance(1e-3);
    }
};

const a = await system();
const carA = a.addSyncedWheeledVehicle(manifest, parts,
    { position: [0, 0, 0.5], createPowertrain: true, createTires: true });
assert.ok(carA.powertrain);
assert.equal(carA.simplePowertrain().gear, 1);
const b = await system();
const carB = b.addSyncedWheeledVehicle(plain, parts, { position: [0, 0, 0.5],
    engine: parts["sedan/powertrain/Sedan_EngineSimpleMap.json"],
    transmission: parts["sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json"] });
for (const wheel of carB.wheels) {
    b.world.fitTMeasy(wheel, parts["sedan/tire/Sedan_TMeasyTire.json"]);
    b.world.setTireForceLag(wheel, true);
}
run(a, carA);
run(b, carB);
assert.ok(carA.simplePowertrain().motorshaftSpeed > 0);
assert.deepEqual(a.checkpoint(), b.checkpoint());

// Without the options the keys are ignored: the plain vehicle.
const c = await system();
const carC = c.addSyncedWheeledVehicle(manifest, parts, { position: [0, 0, 0.5] });
assert.equal(carC.powertrain, false);
const d = await system();
d.addSyncedWheeledVehicle(plain, parts, { position: [0, 0, 0.5] });
assert.deepEqual(c.checkpoint(), d.checkpoint());

// Refused with the system unchanged: an engine with createPowertrain, a missing engine file, another tire template.
const e = await system();
const empty = e.checkpoint();
const noEngine = { ...parts };
delete noEngine["sedan/powertrain/Sedan_EngineSimpleMap.json"];
const pac = manifest.replaceAll("Sedan_TMeasyTire.json", "Sedan_Pac02Tire.json");
const withPac = { ...parts, "sedan/tire/Sedan_Pac02Tire.json": await read("sedan/tire/Sedan_Pac02Tire.json") };
for (const [text, catalog, options] of [
    [manifest, parts, { createPowertrain: true, engine: "x", transmission: "y" }],
    [manifest, noEngine, { createPowertrain: true }],
    [pac, withPac, { createTires: true }],
    [manifest, parts, { createTires: 1 }],
]) {
    assert.throws(() => e.addSyncedWheeledVehicle(text, catalog, { position: [0, 0, 0.5], ...options }), RangeError);
    assert.deepEqual(e.checkpoint(), empty);
}
console.log("wheeled manifest: created powertrain and tires match the vehicle composed by hand");
