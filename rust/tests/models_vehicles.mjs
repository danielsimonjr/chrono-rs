// The wheeled vehicle classes CityBus_Vehicle, HMMWV_VehicleFull,
// HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle, against the
// descriptions that createVehicleModels returns through Wasm: the same CSVs
// as models_vehicles.rs. Generator: src/tests/rust/models-vehicles.sh.
// Each vehicle description names the class of each part in its "Input File"
// keys; the parts are the descriptions of those classes. addWheeledVehicle
// installs the vehicle at the origin, and the spindle and wheel positions,
// the steering link position, the wheelbase and the mass of the world must be
// those of the C++ vehicle initialized at the origin, and the capacity of each
// brake, built from the description with compiledQuirks, that of the class.
// The driven axles must be the compiled ones, except those of UAZBUS_Vehicle
// (UAZBUS_Vehicle.cpp:127 drives the rear axle twice; the description drives
// axles 0 and 1).
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));
const vehicles = await read("models-vehicles.csv"), wheels = await read("models-vehicles-wheels.csv");
const variants = ["CityBus_Vehicle", "HMMWV_VehicleFull", "HMMWV_VehicleFull_RWD_Shafts_RackPinion",
    "HMMWV_VehicleReduced", "mrole_VehicleReduced", "UAZBUS_Vehicle", "UAZBUS_Vehicle_Shafts"];
assert.equal(vehicles.length, variants.length);
const tolerance = 1e-12;
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};

for (const [variant, mass, wheelbase, , , axleCount, ...rest] of vehicles) {
    const name = variants[variant], manifest = models.wheeledJson(name, true), parts = {};
    const [link, compiled] = [rest.slice(0, 3), rest.slice(3, 5)];
    assert.equal(axleCount, 2);
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] });
    close(car.wheelbase, wheelbase, `${name} wheelbase`);
    close(world.massProperties().mass, mass, `${name} mass`);
    world.state(car.steering.link).position.forEach((x, k) => close(x, link[k], `${name} steering link ${k}`));
    const driven = [0, 1].map(i => car.driven[i] ?? -1);
    if (name.startsWith("UAZBUS_Vehicle")) {
        assert.deepEqual(compiled, [1, 1]);
        assert.deepEqual(driven, [0, 1]);
    } else {
        assert.deepEqual(driven, compiled, name);
    }
    const spindles = [car.front.spindles, car.rear.spindles];
    let seen = 0;
    for (const [, axle, wheel, ...p] of wheels.filter(w => w[0] === variant)) {
        // A hub brake is a brake ID; a shaft brake is a clutch whose limit is its capacity.
        const brake = car.brakes[2 * axle + (wheel % 2)], shaft = typeof brake === "object";
        assert.equal(Number(shaft), p[6], `${name} brake kind ${axle} ${wheel}`);
        let capacity;
        if (shaft) {
            system.train.setClutchModulation(brake.clutch, 1);
            capacity = system.train.clutchState(brake.clutch).limits[1];
        } else {
            world.setBraking(brake, 1);
            capacity = world.brakeState(brake).capacity;
        }
        close(capacity, p[7], `${name} brake ${axle} ${wheel}`);
        const side = wheel % 2;
        const id = wheel < 2 ? car.wheels[2 * axle + side] : car.outerWheels[axle][side];
        world.state(spindles[axle][side]).position.forEach((x, k) => close(x, p[k], `${name} spindle ${axle} ${wheel} ${k}`));
        world.wheelState(id).position.forEach((x, k) => close(x, p[3 + k], `${name} wheel ${axle} ${wheel} ${k}`));
        seen++;
    }
    assert.equal(seen, name.startsWith("CityBus") ? 6 : 4);
}
// The rear brakes of UAZBUS_Vehicle: the rear classes (1500 N.m) by default, the front classes
// (1600 N.m) that UAZBUS_Vehicle.cpp builds with compiledQuirks.
for (const [quirks, rear] of [[false, 1500], [true, 1600]]) {
    const manifest = models.wheeledJson("UAZBUS_Vehicle", quirks), parts = {};
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] });
    const capacity = car.brakes.map(id => {
        system.world.setBraking(id, 1);
        return system.world.brakeState(id).capacity;
    });
    assert.deepEqual(capacity, [1600, 1600, rear, rear]);
}
assert.equal(models.wheeledJson("CityBus_Vehicle", true), models.json("CityBus_Vehicle"));
assert.throws(() => models.wheeledJson("UAZBUS_Vehicle", 1));
// A catalog without one of the named parts is rejected.
{
    const manifest = models.json("UAZBUS_Vehicle"), parts = {};
    for (const [, part] of manifest.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    delete parts.UAZBUS_RotaryArm;
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    assert.throws(() => system.addWheeledVehicle(manifest, parts, { position: [0, 0, 0] }));
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
