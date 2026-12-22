// The chassis, wheel and simple brake classes of the HMMWV, Sedan and CityBus
// models against the descriptions that createVehicleModels returns through Wasm:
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
const classes = ["HMMWV_Chassis", "Sedan_Chassis", "CityBus_Chassis", "HMMWV_Wheel", "Sedan_Wheel",
    "CityBus_Wheel", "HMMWV_BrakeSimple", "Sedan_BrakeSimple", "CityBus_BrakeSimple"];
const rows = (await readFile(new URL("models-parts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, classes.length);

let worst = 0, count = 0;
for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 25, `row ${n}`);
    const [variant, kind] = row;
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
    } else {
        actual = [d["Maximum Torque"]];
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

// Steering direction. A C++ run (src/tests/rust/models-steering-turn.sh) of Sedan_Vehicle, CityBus_Vehicle and HMMWV_VehicleFull (Pitman arm)
// on a fixed chassis without gravity, 1 s at each input, gives the mean yaw of the two front wheels
// about Z: at +0.2 Sedan 0.12808, CityBus 0.13008 and HMMWV 0.10405 rad (a left turn), at -0.2
// -0.12808, -0.14213 and -0.10405 rad. At full input the Sedan rack travels 0.08 m and its left tie
// rod passes dead center, so the C++ result there depends on the path; it is not compared.
// Tolerance, declared before the comparison: 10 % of the C++ value, for the free chassis here.
const yawOf = q => {
    const [w, x, y, z] = q;
    return Math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z));
};
const turns = { HMMWV: [0.10405, -0.10405], Sedan: [0.12808, -0.12808], CityBus: [0.13008, -0.14213] };
for (const [file, prefix] of [["hmmwv/vehicle/HMMWV_Vehicle_4WD.json", "HMMWV"],
    ["sedan/vehicle/Sedan_Vehicle.json", "Sedan"], ["citybus/vehicle/CityBus_Vehicle.json", "CityBus"]]) {
    const read = name => readFile(new URL(`../../data/vehicle/${name}`, import.meta.url), "utf8");
    const manifest = await read(file), parts = {};
    for (const [, name] of manifest.matchAll(/Input File"\s*:\s*"([^"]+)"/g)) {
        const part = name.match(/([^/]+)\.json$/)[1].replace(/_(Front|Rear)$/, "");
        parts[name] = names.has(part) ? models.json(part) : await read(name);
    }
    for (const [k, input] of [0.2, -0.2].entries()) {
        const system = await createShaftCoupledSystem(module, [0, 0, 0]);
        const { world } = system;
        const car = system.addWheeledVehicle(manifest, parts, { position: [0, 0, 1] });
        world.setSteering(car.steering.actuator, input);
        for (let i = 0; i < 1000; i++) system.step(1e-3);
        const chassis = yawOf(world.state(car.chassis.body).orientation);
        const yaw = car.front.spindles.map(id => yawOf(world.state(id).orientation) - chassis);
        const mean = 0.5 * (yaw[0] + yaw[1]), expected = turns[prefix][k];
        assert.ok(Math.abs(mean - expected) < 0.1 * Math.abs(expected), `${prefix} steering ${input}: ${mean} against ${expected}`);
        console.log(`${prefix} steering ${input}: mean front yaw ${mean.toFixed(5)} rad, C++ ${expected}`);
    }
}
