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
