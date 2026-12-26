// The car wrapper classes Sedan, BMW_E90, ARTcar, G500, Gator, CityBus and Cherokee through Wasm against the compiled
// wrappers (src/tests/rust/models-car-wrappers.sh), the tables of rust/tests/models_car_wrappers.rs: the defaults of both
// constructors and the classes of each option set by vehicleModelParts, exactly, and chassisFixed of addVehicleModel, with
// the truck wrappers.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const words = async name => (await readFile(new URL(name, import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));
const models = await createVehicleModels(module);

// The constructor with a ChSystem* gives G500 simple brakes (G500.cpp:55) and CityBus rigid tires (CityBus.cpp:55).
const differences = [];
const defaults = await words("models-car-wrappers-defaults.csv");
assert.equal(defaults.length, 14);
for (const r of defaults) {
    const { options: o } = models.vehicleModelParts(r[0]);
    assert.deepEqual([o.contactMethod, o.chassisCollision, o.chassisFixed], [r[2], r[3], r[4] === "1"]);
    for (const [key, column] of [["engine", 5], ["transmission", 6], ["drive", 10]])
        if (r[column] !== "-") assert.equal(o[key], r[column], `${r[0]} ${key}`);
    for (const [key, column] of [["tire", 7], ["brake", 8]])
        if (r[column] !== "-" && o[key] !== r[column]) differences.push([r[0], r[1], r[column]]);
    assert.equal(o.brakeLocking, false);
    assert.deepEqual([o.tireStepSize, ...o.position, ...o.rotation, o.speed, ...o.wheelSpeeds, o.aerodynamicDrag ? 1 : 0],
        r.slice(12).map(Number), r[0]);
}
assert.deepEqual(differences, [["G500", "1", "simple"], ["CityBus", "1", "rigid"]]);

const choices = await words("models-car-wrappers-choices.csv");
assert.equal(choices.length, 85);
for (const r of choices) {
    const options = { tire: r[1] };
    ["engine", "transmission", "brake", "drive"].forEach((key, k) => { if (r[2 + k] !== "-") options[key] = r[2 + k]; });
    const parts = models.vehicleModelParts(r[0], options);
    assert.equal(parts.vehicle.replace(/_Shafts$/, "").replace(/_RWD$/, ""), r[6], r.join());
    const powered = parts.engine !== null && parts.transmission !== null;
    assert.deepEqual(powered ? [parts.engine, parts.transmission] : ["-", "-"], [r[7], r[8]], r.join());
    assert.equal(parts.tire, r[9].split("|")[0], r.join());
    const vehicle = JSON.parse(models.json(parts.vehicle));
    assert.equal(vehicle.Axles.map(a => a["Left Brake Input File"] ?? "-").join("|"), r[10], r.join());
    assert.equal(vehicle["Steering Subsystems"].map(s => s["Input File"]).join("|"), r[11], r.join());
    const tire = JSON.parse(models.json(parts.tire));
    assert.equal(tire.Design?.["Mass [kg]"] ?? tire.Mass, Number(r[12].split("|")[0]), r.join());
    assert.equal(vehicle.Driveline["Input File"], r[13], r.join());
}
for (const [name, options] of [["Gator", { tire: "pac02" }], ["Gator", { steering: "pitmanArm" }],
    ["Sedan", { drive: "awd" }]])
    assert.throws(() => models.vehicleModelParts(name, options), RangeError, name);
for (const drive of ["awd6", "awd8", "simpleXwd"])
    assert.equal(models.vehicleModelParts("Gator", { drive }).vehicle, "Gator_Vehicle");

const fixed = await words("models-car-wrappers-fixed.csv");
assert.equal(fixed.length, 15);
// The bound in m of the compiled Kraz after the step; measured: 1.1e-9 m native, 1.4e-9 m in Wasm.
const KRAZ_STEP = 1e-8;
const step = async (name, options) => {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setJointSolver("chrono-bb");
    system.world.resetWheelTerrain(0, 0.8);
    const car = system.addVehicleModel(name, { tire: "tmeasy", position: [1, 2, 0.6], ...options });
    car.synchronize({ throttle: 1, steering: 0, braking: 0 });
    car.advance(1e-3);
    return car.state().position;
};
for (const r of fixed) {
    let expected = r.slice(1, 4).map(Number);
    if (r[0] === "Kraz") {
        // Kraz_tractor_Chassis.cpp:39-40 drops the argument: the compiled chassis moves, as under the switch.
        const moved = await step(r[0], { chassisFixed: true, compiledQuirks: true });
        const gap = Math.hypot(...moved.map((x, k) => x - expected[k]));
        console.log(`compiled Kraz with a fixed chassis: ${gap.toExponential(1)} m`);
        expected = [1, 2, 0.6];
        assert.ok(gap <= KRAZ_STEP && Math.hypot(...moved.map((x, k) => x - expected[k])) > 1e-6);
    }
    for (const chassisFixed of [true, false]) {
        const position = await step(r[0], { chassisFixed });
        assert.equal(position.every((x, k) => Math.abs(x - expected[k]) <= 1e-15), chassisFixed, `${r[0]} ${position}`);
    }
}
console.log(`car wrappers: ${defaults.length} defaults, ${choices.length} option sets and ${fixed.length} fixed chassis match`);
