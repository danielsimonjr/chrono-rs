// The chassis, wheel, simple brake and shaft brake classes of the ARTcar, BMW E90, CityBus, FEDA,
// Gator, G500, Generic, HMMWV, Jeep Cherokee, Sedan, MAN, mrole and UAZBUS models against the descriptions that createVehicleModels returns through Wasm:
// the same CSV as models_parts.rs. Generator: src/tests/rust/models-parts.sh.
// The mass, center and inertia of a chassis and of a wheel are read back from the world that
// holds them. The brakes are read back from three vehicles of data/vehicle whose part files are
// replaced by the class descriptions where the table has the class.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
// Classes in the order of the generator: chassis, wheels, simple brakes, shaft brakes.
const kinds = [
    ["ARTcar", "BMW_E90", "CityBus", "FEDA", "Gator", "G500", "Generic", "HMMWV", "Cherokee", "Sedan"]
        .map(m => `${m}_Chassis`),
    ["ARTcar_Wheel", "BMW_E90_FrontWheel", "BMW_E90_RearWheel", "CityBus_Wheel", "FEDA_Wheel", "Gator_Wheel",
        "G500_Wheel", "Generic_Wheel", "HMMWV_Wheel", "Cherokee_Wheel", "Sedan_Wheel"],
    ["ARTcar", "CityBus", "FEDA", "Gator", "G500", "G500", "Generic", "HMMWV", "Sedan"]
        .map((m, i) => `${m}_BrakeSimple${m === "G500" ? ["Front", "Rear"][i - 4] : ""}`),
    ["ARTcar", "BMW_E90", "FEDA", "Gator", "G500", "G500", "Generic", "Cherokee"]
        .map((m, i) => `${m}_BrakeShafts${m === "G500" ? ["Front", "Rear"][i - 4] : ""}`),
];
// Block of the MAN, mrole, UAZBUS, CityBus and HMMWV parts, kinds in the same order.
const block = [
    ["MAN_5t", "MAN_7t", "MAN_10t", "mrole", "UAZBUS"].map(m => `${m}_Chassis`),
    ["MAN_5t", "mrole", "UAZBUS"].map(m => `${m}_Wheel`),
    ["MAN_5t_BrakeSimple", "mrole_BrakeSimple", "UAZBUS_BrakeSimpleFront", "UAZBUS_BrakeSimpleRear"],
    ["CityBus", "HMMWV", "MAN_5t", "mrole"].map(m => `${m}_BrakeShafts`)
        .concat(["UAZBUS_BrakeShaftsFront", "UAZBUS_BrakeShaftsRear"]),
];
const classes = [...kinds.flat(), ...block.flat()];
const kindOf = [...kinds, ...block].flatMap((names, k) => names.map(() => k % 4));
const rows = (await readFile(new URL("models-parts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, classes.length);

let worst = 0, count = 0;
for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 25, `row ${n}`);
    const [variant, kind] = row;
    assert.equal(variant, n);
    assert.equal(kind, kindOf[variant], classes[variant]);
    const json = models.json(classes[variant]);
    const d = JSON.parse(json);
    let actual;
    if (kind === 0) {
        const [c] = d.Components;
        assert.equal(d.Components.length, 1);
        assert.equal(c.Void, false);
        assert.deepEqual(c["Centroidal Frame"].Orientation, [1, 0, 0, 0]);
        const world = await createSystem(module, [0, 0, -9.81]);
        world.addChassis(json);
        const { mass, center, inertia } = world.massProperties();
        actual = [mass, ...center, ...inertia.flat(),
            ...d["Driver Position"].Location, ...d["Driver Position"].Orientation, ...d["Rear Connector Location"]];
    } else if (kind === 1) {
        const world = await createSystem(module, [0, 0, -9.81]);
        const id = world.addBody({ mass: 10, position: [0, 0, 1] });
        const bare = world.massProperties();
        world.addWheel(id, json);
        const { mass, inertia } = world.massProperties();
        actual = [mass - bare.mass, ...[0, 1, 2].map(i => inertia[i][i] - bare.inertia[i][i]),
            d.Visualization.Radius, d.Visualization.Width];
    } else if (kind === 2) {
        assert.equal(d.Template, "BrakeSimple");
        actual = [d["Maximum Torque"]];
    } else {
        assert.equal(d.Template, "BrakeShafts");
        actual = [d["Maximum Torque"], d["Shaft Inertia"]];
    }
    assert.ok(row.slice(2 + actual.length).every(x => x === 0), classes[variant]);
    actual.forEach((a, i) => {
        const e = row[2 + i];
        const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
        worst = Math.max(worst, error);
        assert.ok(error < 1e-12, [classes[variant], i, a, e].join(" "));
        count++;
    });
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);

// Parts whose class is in the table take its description; the others (the CityBus toe-bar front
// axle) come from the data files. The Sedan file puts double wishbones on both axles, where Sedan_Vehicle has a
// multi-link rear suspension.
const names = new Set(models.classes().map(c => c.name));
const torque = { HMMWV: 4000, Sedan: 2000, CityBus: 10000 };
const classParts = {
    HMMWV: ["BrakeSimple", "Chassis", "DoubleWishboneFront", "DoubleWishboneRear", "Driveline4WD", "PitmanArm", "Wheel"],
    Sedan: ["BrakeSimple", "Chassis", "DoubleWishbone", "Driveline2WD", "RackPinion", "Wheel"],
    CityBus: ["BrakeSimple", "Chassis", "Driveline2WD", "LeafspringAxle", "RotaryArm", "Wheel"],
};
for (const [file, prefix, wheelCount] of [["hmmwv/vehicle/HMMWV_Vehicle_4WD.json", "HMMWV", 4],
    ["sedan/vehicle/Sedan_Vehicle.json", "Sedan", 4], ["citybus/vehicle/CityBus_Vehicle.json", "CityBus", 6]]) {
    const read = name => readFile(new URL(`../../data/vehicle/${name}`, import.meta.url), "utf8");
    const manifest = await read(file), parts = {}, replaced = new Set();
    for (const [, name] of manifest.matchAll(/Input File"\s*:\s*"([^"]+)"/g)) {
        const part = name.match(/([^/]+)\.json$/)[1].replace(/_(Front|Rear)$/, "");
        if (names.has(part)) replaced.add(part);
        parts[name] = names.has(part) ? models.json(part) : await read(name);
    }
    assert.deepEqual([...replaced].sort(), classParts[prefix].map(p => `${prefix}_${p}`));
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 1] });
    for (const id of car.brakes) {
        world.setBraking(id, 1);
        assert.equal(world.brakeState(id).capacity, torque[prefix], file);
    }
    // Each wheel takes the class tire. At rest 2 cm of depth give the load of its spring.
    const tire = models.json(`${prefix}_TMeasyTire`), { Design: size, Parameters: p } = JSON.parse(tire);
    const wheels = [...car.wheels, ...(car.outerWheels ?? []).filter(Boolean).flat()];
    assert.equal(wheels.length, wheelCount, file);
    const spindles = [...car.front.spindles, ...car.rear.spindles];
    for (const [i, wheel] of wheels.entries()) {
        world.fitTMeasy(wheel, tire);
        const z = world.state(spindles[i < 4 ? i : i - 2]).position[2];
        world.setWheelRoad(wheel, [0, 0, z - size["Unloaded Radius [m]"] + 0.02], [0, 0, 1], 0.8);
        const load = world.wheelState(wheel).force[2], spring = 0.02 * p.Vertical["Vertical Tire Stiffness [N/m]"];
        assert.ok(Math.abs(load - spring) < 1e-9 * spring, [file, i, load, spring].join(" "));
    }
    system.step(1e-4);
    assert.ok(world.state(car.chassis.body).velocity.every(Number.isFinite), file);
}

// Steering direction against models-steering-turn.csv (src/tests/rust/models-steering-turn.sh): the
// yaw about Z of the two front spindles of Sedan_Vehicle (variant 0), CityBus_Vehicle (1) and
// HMMWV_VehicleFull with a Pitman arm (2) after 1 s at each steering input, on a fixed chassis
// without gravity; positive yaw turns left. Here each vehicle of data/vehicle is built from the
// class descriptions on a free chassis without gravity, and the yaw is taken relative to the
// chassis. The rack takes the correction clamp of 0.6 m/s that the C++ system applies by default
// (ChSystem::max_penetration_recovery_speed); without it the Sedan rack steps at once and its left
// wheel turns the other way at full input. Variants 3 and 4 (Pitman arm shafts, HMMWV rack) have no
// vehicle file here and are not compared.
// Tolerance, declared before the comparison: 1e-3 rad absolute, for the free chassis (measured 1.4e-4).
const yawOf = ([w, x, y, z]) => Math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z));
const turnTolerance = 1e-3;
const turns = (await readFile(new URL("models-steering-turn.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(turns.length, 25);
let worstTurn = 0;
for (const [variant, file, prefix] of [[0, "sedan/vehicle/Sedan_Vehicle.json", "Sedan"],
    [1, "citybus/vehicle/CityBus_Vehicle.json", "CityBus"], [2, "hmmwv/vehicle/HMMWV_Vehicle_4WD.json", "HMMWV"]]) {
    const read = name => readFile(new URL(`../../data/vehicle/${name}`, import.meta.url), "utf8");
    const manifest = await read(file), parts = {};
    for (const [, name] of manifest.matchAll(/Input File"\s*:\s*"([^"]+)"/g)) {
        const part = name.match(/([^/]+)\.json$/)[1].replace(/_(Front|Rear)$/, "");
        parts[name] = names.has(part) ? models.json(part) : await read(name);
    }
    for (const [, input, left, right] of turns.filter(row => row[0] === variant)) {
        const system = await createShaftCoupledSystem(module, [0, 0, 0]);
        const { world } = system;
        const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 1] });
        if (variant === 0) world.setRackSpeedLimit(car.steering.actuator, 0.6);
        world.setSteering(car.steering.actuator, input);
        for (let i = 0; i < 1000; i++) system.step(1e-3);
        const chassis = yawOf(world.state(car.chassis.body).orientation);
        const yaw = car.front.spindles.map(id => yawOf(world.state(id).orientation) - chassis);
        for (const [k, expected] of [left, right].entries()) {
            const error = Math.abs(yaw[k] - expected);
            worstTurn = Math.max(worstTurn, error);
            assert.ok(error < turnTolerance, `${prefix} steering ${input} wheel ${k}: ${yaw[k]} against ${expected}`);
        }
    }
}
console.log(`30 front wheel yaws, largest error ${worstTurn.toExponential(2)} rad`);
