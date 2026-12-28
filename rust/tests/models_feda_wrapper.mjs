// Constructor defaults and wrapper forwarding in FEDA.cpp.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const models = await createVehicleModels(module);
const defaults = models.vehicleModelParts("FEDA");
assert.equal(defaults.vehicle, "FEDA_Vehicle");
assert.equal(defaults.engine, "FEDA_EngineSimpleMap");
assert.equal(defaults.transmission, "FEDA_AutomaticTransmissionSimpleMap");
assert.equal(defaults.tire, "FEDA_RigidTire");
assert.equal(defaults.options.tirePressure, 60 * 6894.76);
assert.equal(defaults.options.damperMode, 1);
assert.equal(defaults.options.rideHeight, 1);
for (const options of [{ damperMode: 0 }, { damperMode: 4 }, { rideHeight: 3 }, { rideHeight: 1.5 }])
    assert.throws(() => models.vehicleModelParts("FEDA", options), RangeError);
for (const [rideHeight, damperMode, brake] of [[1, 1, "simple"], [0, 2, "shafts"], [2, 3, "simple"]]) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel("FEDA", { tire: "tmeasy", rideHeight, damperMode, brake });
    assert.equal(car.wheels.length, 4);
    const states = Array.from({ length: 8 }, (_, i) => system.world.springStates(i));
    assert.equal(states.filter(v => v.length === 2).length, damperMode === 1 ? 4 : 0);
    car.synchronize({ throttle: 0, braking: 0, steering: 0 });
    car.advance(1e-3);
    assert.ok(system.world.state(car.chassis).velocity.every(Number.isFinite));
}

{
    const options = { contactMethod: "smc", chassisFixed: true, chassisCollision: "primitives",
        engine: "simpleMap", transmission: "automaticSimpleMap", tire: "tmeasy", tireCollision: "fourPoints",
        tirePressure: 400000, tireStepSize: 0.0005, position: [1, 2, 1], speed: 2,
        wheelSpeeds: [4, 4, 4, 4], aerodynamicDrag: [0.5, 3, 1.2] };
    assert.equal(models.vehicleModelParts("FEDA", options).options.tirePressure, 400000);
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setSmc();
    const car = system.addVehicleModel("FEDA", options);
    car.lockAxleDifferential(-1, true);
    const shapes = car.visualShapes({ chassis: "primitives", suspension: "primitives",
        steering: "primitives", wheel: "primitives", tire: "primitives" });
    assert.ok(shapes.bodies.length);
    assert.ok(car.debugLog().constraints.length);
}

// Exercise the installed FEDA transmission at the C++ prescribed shaft speeds.
for (const [file, count] of [["models-powertrain.csv", 356], ["models-powertrain-shift.csv", 48]]) {
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel("FEDA", { tire: "tmeasy" });
    assert.notEqual(car.driveshaft, null);
    let seen = 0;
    for (const line of csv.split("\n")) {
        if (!line.startsWith("3,")) continue;
        const row = line.split(",").map(Number);
        assert.equal(row.length, 10);
        const [, step, mode, throttle, speed, gear] = row;
        assert.equal(step, seen);
        car.setDriveMode(["forward", "neutral", "reverse"][mode]);
        system.train.setShaftMotion(car.driveshaft, { speed });
        car.synchronize({ throttle });
        const q = car.simplePowertrain();
        assert.equal(q.gear, gear, line);
        [q.gearRatio, q.motorshaftSpeed, q.motorTorque, q.driveshaftTorque].forEach((a, i) => {
            const b = row[6 + i];
            assert.ok(Math.abs(a - b) < 1e-11 * Math.max(1, Math.abs(b)), `${a} vs ${b} in ${line}`);
        });
        seen++;
    }
    assert.equal(seen, count);
}

// Only the archived TMeasy path discarded the caller's collision method.
for (const tire of ["tmeasy", "tmsimple", "pac02"]) {
    for (const [method, label] of [[null, "single"], ["singlePoint", "single"], ["fourPoints", "four-points"],
        ["envelope", "envelope"]]) {
        for (const compiledQuirks of [false, true]) {
            const options = { tire, compiledQuirks };
            if (method) options.tireCollision = method;
            const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
            const car = system.addVehicleModel("FEDA", options);
            const expected = compiledQuirks && tire === "tmeasy" ? "single" : label;
            assert.equal(car.wheels.length, 4);
            for (const wheel of car.wheels) {
                assert.equal(system.world.wheelDiscMethod(wheel), expected, JSON.stringify(options));
            }
        }
    }
}

{
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setJointSolver("chrono-bb");
    system.world.setBbContactSettings({ maxIterations: 1500 });
    system.world.setMaxPenetrationRecoverySpeed(0.6);
    system.world.resetWheelTerrain(0, Math.fround(0.9));
    const car = system.addVehicleModel("FEDA", {
        tire: "tmeasy", position: [0, 0, 0.48], speed: 6, wheelSpeeds: [12, 12, 12, 12], compiledQuirks: true,
    });
    const csv = await readFile(new URL("models-feda-rolling.csv", import.meta.url), "utf8");
    const lines = csv.trimEnd().split("\n");
    assert.equal(lines.length, 101);
    // Absolute bounds by column, from the two replays documented in README.md.
    const bounds = [0, 1e-14, 0.00021, 0.00022, 0.00072, 0.0041, 0.027, 0.027, 0.027, 0.027, 0, 0.33, 4.1, 1e-9];
    for (const [i, line] of lines.entries()) {
        const reference = line.split(",").map(Number);
        const v = car.state(), q = car.simplePowertrain();
        const actual = [i, system.world.time, ...v.position, v.speed, ...v.spindleOmegas, q.gear,
            q.motorshaftSpeed, q.driveshaftTorque, v.mass];
        assert.equal(reference.length, bounds.length);
        assert.equal(actual.length, bounds.length);
        assert.equal(reference[10], i < 2 || (i >= 3 && i < 9) ? 1 : i < 25 ? 2 : 3);
        for (const [col, value] of actual.entries()) {
            assert.ok(Math.abs(value - reference[col]) <= bounds[col],
                `step ${i} column ${col}: ${value} vs C++ ${reference[col]} (limit ${bounds[col]})`);
        }
        if (i < 100) {
            car.synchronize({ throttle: i < 50 ? 0.4 : 0.8 });
            car.advance(1e-3);
        }
    }
}
