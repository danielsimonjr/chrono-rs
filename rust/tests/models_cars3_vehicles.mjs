// The vehicle classes of the Sedan, BMW E90, ARTcar, G500, Gator, CityBus, Jeep Cherokee and HMMWV models through Wasm:
// assembly, spring and shock getters, LogHardpointLocations, DebugLog and SetInitWheelAngVel, against the same table
// (models-cars3-vehicles.csv) and with the same tolerances as rust/tests/models_cars3_vehicles.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-cars3-vehicles.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(","));
const CLOSED = 3e-15, RELATIVE = 3e-13;
const VARIANTS = ["Sedan_Vehicle", "Sedan_Vehicle_Shafts", "BMW_E90_Vehicle", "ARTcar_Vehicle", "G500_Vehicle",
    "G500_Vehicle_Shafts", "Gator_Vehicle", "Gator_Vehicle_Shafts", "Gator_Vehicle_RWD", "Gator_Vehicle_RWD_Shafts",
    "CityBus_Vehicle", "CityBus_Vehicle_Shafts", "Cherokee_Vehicle", "HMMWV_VehicleFull",
    "HMMWV_VehicleFull_RWD_Shafts_RackPinion", "HMMWV_VehicleFull_Tierods",
    "HMMWV_VehicleFull_RWD_Shafts_RackPinion_Tierods"];
const models = await createVehicleModels(module);
const worst = { length: 0, ratio: 0, compared: 0 };
const near = (a, b, what) => {
    const error = Math.abs(a - b);
    assert.ok(error <= CLOSED, `${what}: ${a} against ${b}`);
    worst.length = Math.max(worst.length, error);
    worst.compared++;
};
const ratio = (a, b, bound, what) => {
    const error = Math.abs(a / b - 1);
    assert.ok(error <= bound, `${what}: ${a} against ${b}`);
    worst.ratio = Math.max(worst.ratio, error);
    worst.compared++;
};
// The descriptions that the Input File keys of a vehicle name.
const inputFiles = name => {
    const files = {};
    JSON.parse(models.json(name), (key, value) => {
        if (key.endsWith("Input File")) files[value] = models.json(value);
        return value;
    });
    return files;
};
const install = async (name, z, options = {}) => {
    const system = await createShaftCoupledSystem(module);
    const car = system.addSyncedWheeledVehicle(models.json(name), inputFiles(name), { position: [0, 0, z], ...options });
    return { system, car };
};
let rods = 0;
const SIDES = ["left", "right"];
for (const [k, name] of VARIANTS.entries()) {
    const rows = kind => table.filter(r => r[0] === String(k) && r[1] === String(kind)).map(r => r.slice(2));
    const description = JSON.parse(models.json(name));

    // Assembly.
    {
        const { system, car } = await install(name, 0);
        const v = rows(0)[0].map(Number);
        ratio(car.state().mass, v[13], CLOSED, `${name} mass`);
        near(car.wheelbase(), v[2], name);
        near(car.limits().minTurningRadius, v[3], name);
        near(car.limits().maxSteeringAngle, v[4], name);
        system.world.state(car.chassis).position.forEach((x, i) => near(x, v[10 + i], `${name} chassis`));
        for (const r of rows(1).map(x => x.map(Number))) {
            const [axle, index] = r, at = 2 * axle + index % 2;
            car.spindle(axle, SIDES[index % 2]).position.forEach((x, i) => near(x, r[2 + i], `${name} spindle`));
            if (index < 2) system.world.wheelState(car.wheels[at]).position.forEach((x, i) => near(x, r[5 + i], name));
            // A hub brake has an ID; a shaft brake and a wheel without a brake have none.
            assert.equal(car.brakes[at] !== null, r[8] === 0, `${name} brake`);
        }
        // The analytical driveline of the Gator has no driveshaft.
        assert.equal(car.driveshaft === null, description.Driveline["Input File"] === "Gator_SimpleDriveline", name);
    }

    // Springs, shocks and constraints with the chassis rolled by 0.02 rad about its center of mass.
    {
        const { system, car } = await install(name, 0.5);
        const { world } = system, com = world.state(car.chassis).position;
        const [c, s] = [Math.cos(0.02), Math.sin(0.02)], z = 0.5 - com[2];
        const reference = { position: [0, com[1] - c * com[1] - s * z, com[2] - s * com[1] + c * z],
            orientation: [Math.cos(0.01), Math.sin(0.01), 0, 0] };
        world.setReferenceToWorld(car.chassis, reference);
        world.setAngularVelocity(car.chassis, [0.3, 0, 0]);
        const log = car.debugLog();
        for (const r of rows(2).map(x => x.map(Number))) {
            const [axle, side] = r, { spring, shock } = car.suspension(axle, side);
            assert.deepEqual([spring === null, shock === null], [r[3] === 0, r[6] === 0], name);
            assert.deepEqual([log.springs[axle][side], log.shocks[axle][side]], [spring, shock]);
            if (spring) {
                near(spring.length, r[3], `${name} spring`);
                near(spring.deformation, r[4], `${name} spring`);
                ratio(spring.force, r[5], RELATIVE, `${name} spring`);
            }
            if (shock) {
                near(shock.length, r[6], `${name} shock`);
                near(shock.velocity, r[7], `${name} shock`);
                ratio(shock.force, r[8], RELATIVE, `${name} shock`);
            }
        }
        const groups = log.constraints.map(b => b.steering === undefined ? 2 * b.axle + b.side : 100 + b.steering);
        assert.deepEqual(groups, [0, 1, 2, 3, 100], name);
        for (const [group, label, , ...text] of rows(4)) {
            const joint = log.constraints[groups.indexOf(Number(group))].joints.find(j => j.name === label);
            assert.ok(joint, `${name}: no ${label}`);
            const one = ["Actuator", "Revolute-spherical", "Tierod distance", "Bell Crank point-plane", "Axle tube prismatic"];
            const count = one.includes(label) ? 1 : ["Prismatic", "Strut cylindrical"].includes(label) ? 2 : 3;
            const norm = Math.sqrt(text.slice(0, count).reduce((sum, x) => sum + Number(x) ** 2, 0));
            // Two definitions of the rack travel, 4.0e-7 m apart, as in the native test.
            if (label === "Actuator") assert.ok(Math.abs(joint.position - norm) <= 1e-6, `${name} ${label}`);
            else near(joint.position, norm, `${name} ${group} ${label}`);
        }
        assert.deepEqual(car.debugLog({ springs: false, constraints: false }), { shocks: log.shocks });
        // Refused queries leave the state as it is.
        const before = system.checkpoint();
        for (const [axle, side] of [[2, 0], [0, 2], [-1, 0], [0, "left"], [NaN, 0]])
            assert.throws(() => car.suspension(axle, side), RangeError);
        assert.throws(() => car.debugLog({ springs: 1 }));
        assert.deepEqual(system.checkpoint(), before);
    }

    // The tie rods of the HMMWV with tierod bodies.
    for (const r of rows(8).map(x => x.map(Number))) {
        const rod = JSON.parse(models.json(description.Axles[r[0]]["Suspension Input File"])).Tierod;
        assert.deepEqual([r[0], rod.Mass, rod.Radius, ...rod.Inertia], r, name);
        worst.compared += 5;
        rods++;
    }

    // Hardpoints by name.
    {
        const ours = models.hardpoints(name), expected = [null, null];
        for (const [axle, label, ...p] of rows(3)) (expected[axle] ??= {})[label] = p.map(Number);
        assert.deepEqual(ours, expected, name);
        worst.compared += rows(3).length;
    }

    // SetInitWheelAngVel.
    {
        const { car } = await install(name, 0.5, { spin: [1, 2, 3, 4], speed: 2.5 });
        const v = rows(5)[0].map(Number);
        assert.deepEqual([0, 1].flatMap(a => SIDES.map(s => car.spindle(a, s).omega)), v.slice(0, 4), name);
        near(car.state().speed, v[4], name);
    }
}
for (const name of ["", "Sedan", "Sedan_Wheel", "M113_Vehicle", "Sedan_Vehicle\0", 1])
    assert.throws(() => models.hardpoints(name));
assert.equal(rods, 4);
console.log(`models cars3 vehicles: ${VARIANTS.length} vehicles, ${worst.compared} values, largest errors ` +
    `${worst.length.toExponential(1)} (m, m/s, rad), ${worst.ratio.toExponential(1)} relative`);
