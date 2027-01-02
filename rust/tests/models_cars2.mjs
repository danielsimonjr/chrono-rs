// The subsystem classes of the family tables bmw.tsv, ... against the descriptions that createVehicleModels returns
// through Wasm: the same CSVs as models_cars2.rs. Generator: src/tests/rust/models-cars2.sh.
// Values: each row is read back from the JSON description (angles converted from degrees, the strut track as twice
// the spindle offset, the shock rest length 0 of a damper). The anti-roll bars are also installed by addAntirollBar
// between two support bodies of a fixed chassis: the composite of antirollInertia gives the arm mass and inertia.
// Forces: the Spring and Shock objects of each description are installed by addTsda between a fixed body and a free
// body at the sampled length, moving apart at the sampled speed; springState gives the force of the class.
// Driveline: Gator_SimpleDriveline as the one-axle SimpleDrivelineXWD of its description, attached by
// addSimpleDriveline to two shafts at the speeds of each case: driveshaft speed and spindle torques after
// synchronize, and after disconnect (case 16) no torque and the speed of case 15. Vehicle: the locations, limits
// and driven axles of the Cherokee_Vehicle description against models-cars2-vehicle.csv.
// Tolerance, declared before the comparison: 1e-15 relative to max(1, |value|) for the values, 1e-12 for the
// forces, the driveline and the installed inertias.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const classes = [["BMW_E90_AntiRollBarFront", 0], ["BMW_E90_AntiRollBarRear", 0], ["BMW_E90_MacPhersonStrut", 1],
    ["Gator_SingleWishbone", 2], ["Gator_RigidSuspension", 3], ["Gator_SimpleDriveline", 4],
    ["Cherokee_EngineShafts", 5], ["Cherokee_AutomaticTransmissionShafts", 6], ["Cherokee_SolidAxleFront", 7],
    ["Cherokee_SolidAxleRear", 8], ["CityBus_SolidAxleFront", 11], ["CityBus_SolidAxleRear", 11],
    ["G500_FrontAxle", 10], ["G500_RearAxle", 9]];
const counts = [10, 69, 55, 10, 2, 40, 53, 117, 34, 58, 91, 106];
const rpm = 2 * Math.PI / 60;
const points = (map, scale) => [map.length, ...map.flatMap(([x, y]) => [x * scale, y])];
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(t => t.trim().split("\n").map(line => line.split(",").map(Number)));
const rows = await read("models-cars2.csv"), forces = await read("models-cars2-forces.csv");
const drive = await read("models-cars2-driveline.csv");
let worst = 0, count = 0;
const close = (actual, expected, label, tolerance = 1e-15) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const rad = deg => deg * Math.PI / 180;

const spindle = s => [s.Mass, ...s.COM, ...s.Inertia, s.Radius, s.Width];
function described(kind, d) {
    if (kind === 2) {
        const part = p => [p.Mass, ...p.COM, ...p["Moments of Inertia"], ...p["Products of Inertia"], p.Radius];
        const c = d["Control Arm"];
        return [...spindle(d.Spindle), ...part(d.Upright), ...part(c), ...c["Location Chassis"], ...c["Location Upright"],
            ...d.Tierod["Location Chassis"], ...d.Tierod["Location Upright"], ...d.Shock["Location Chassis"],
            ...d.Shock["Location Arm"], d.Axle.Inertia, rad(d["Camber Angle (deg)"]), rad(d["Toe Angle (deg)"]),
            d.Shock["Free Length"], d.Shock["Spring Coefficient"], d.Shock["Damping Coefficient"]];
    }
    if (kind === 3) return [...spindle(d.Spindle), d.Axle.Inertia];
    if (kind === 5)
        return [d["Motor Block Inertia"], d["Motorshaft Inertia"], ...points(d["Torque Map"], rpm),
            ...points(d["Losses Map"], rpm)];
    if (kind === 6) {
        const g = d["Gear Box"], c = d["Torque Converter"];
        return [d["Transmission Block Inertia"], d["Input Shaft Inertia"], d["Motorshaft Inertia"],
            d["Driveshaft Inertia"], g["Reverse Gear Ratio"], g["Forward Gear Ratios"].length,
            ...g["Forward Gear Ratios"], g["Upshift RPM"], g["Downshift RPM"], g["Shift Latency"],
            ...points(c["Capacity Factor Map"], 1), ...points(c["Torque Ratio Map"], 1)];
    }
    if (kind >= 7 && kind <= 11) {
        const body = (p, com = true) => [p.Mass, ...(com ? p.COM : []), ...p.Inertia, p.Radius];
        const v = [...spindle(d.Spindle), ...body(d["Axle Tube"])];
        if (kind === 9 || kind === 10) {
            const rod = d["Panhard Rod"], bar = d["Anti Roll Bar"];
            v.push(...body(rod, false), ...body(bar, false), bar["Rotational Stiffness"], bar["Rotational Damping"],
                ...rod["Location Axle"], ...rod["Location Chassis"], ...bar["Location Axle"], ...bar["Location Chassis"]);
        }
        if (kind === 10) {
            const k = d.Knuckle;
            v.push(...body(k), ...k["Location Lower"], ...k["Location Upper"], ...k["Location Draglink"],
                ...body(d.Tierod, false), ...d.Tierod["Location Knuckle"], ...body(d.Draglink, false),
                ...d.Draglink["Location Chassis"]);
        }
        if (kind === 7 || kind === 11) {
            // The descriptions of the CityBus solid axles (kind 11) hold no trackbar.
            assert.equal("Trackbar" in d, kind === 7);
            const k = d.Knuckle;
            v.push(...body(k), ...k["Location Lower"], ...k["Location Upper"]);
            for (const l of [d["Upper Link"], d["Lower Link"]])
                v.push(...body(l), ...l["Location Chassis"], ...l["Location Axle"]);
            for (const l of [d.Trackbar, d.Tierod, d.Draglink, d["Bell Crank"]]) if (l) v.push(...body(l, false));
            if (kind === 7) v.push(...d.Trackbar["Location Axle"], ...d.Trackbar["Location Chassis"]);
            v.push(...d.Tierod["Location Knuckle"],
                ...d.Draglink["Location Chassis"], ...d.Draglink["Location Bell Crank"],
                ...d["Bell Crank"]["Location Tierod"], ...d["Bell Crank"]["Location Axle"]);
        }
        assert.ok(!("Free Length" in d.Shock));
        v.push(...d.Spring["Location Chassis"], ...d.Spring["Location Axle"], ...d.Shock["Location Chassis"],
            ...d.Shock["Location Axle"], d.Axle.Inertia, rad(d["Camber Angle (deg)"]), rad(d["Toe Angle (deg)"]),
            d.Spring["Free Length"], 0);
        return v;
    }
    if (kind === 4) {
        assert.equal(d.Template, "SimpleDrivelineXWD");
        assert.equal(d["Template Name"], "GatorCustomDriveline");
        return [1, d["Differential Max Bias"]];
    }
    if (kind === 0)
        return [d.Arm.Mass, ...d.Arm.Inertia, d.Arm.Length, d.Arm.Width, d.Arm.Radius, d.Droplink.Height,
            d.RSD["Spring Coefficient"], d.RSD["Damping Coefficient"]];
    const s = d.Spindle, u = d.Upright, a = d["Control Arm"], t = d.Tierod;
    const bodies = "Mass" in t;
    assert.ok(!("Free Length" in d.Shock));
    return [s.Mass, ...s.COM, ...s.Inertia, s.Radius, s.Width, u.Mass, ...u.COM, ...u.Inertia, u.Radius,
        a.Mass, ...a.COM, ...a.Inertia, a.Radius, ...a["Location Chassis Front"], ...a["Location Chassis Back"],
        ...a["Location Upright"], d.Strut.Mass, ...d.Strut.Inertia, d.Strut.Radius,
        bodies ? 1 : 0, ...(bodies ? [t.Mass, t.Radius, ...t.Inertia] : [0, 0, 0, 0, 0]),
        ...["Tierod", "Spring", "Shock"].flatMap(p => [...d[p]["Location Chassis"], ...d[p]["Location Upright"]]),
        d.Axle.Inertia, rad(d["Camber Angle (deg)"]), rad(d["Toe Angle (deg)"]), d.Spring["Free Length"], 0,
        2 * s.COM[1]];
}

assert.equal(rows.length, classes.length);
for (const [n, row] of rows.entries()) {
    const [name, kind] = classes[n];
    assert.deepEqual(row.slice(0, 2), [n, kind], name);
    assert.equal(row.length, 2 + counts[kind], name);
    const json = models.json(name), d = JSON.parse(json);
    described(kind, d).forEach((x, i) => close(x, row[2 + i], `${name} value ${i}`));
    if (kind === 0) {
        const [mass, ix, iy, iz, length] = row.slice(2, 7);
        const world = await createSystem(module, [0, 0, 0]);
        const chassis = world.addBody({ fixed: true });
        const supports = [world.addBody({ mass: 1, position: [0, 1, 0] }), world.addBody({ mass: 1, position: [0, -1, 0] })];
        const bar = world.addAntirollBar(chassis, supports, json, [1, 0, 0.5]);
        const c = world.antirollInertia(bar, chassis, [1, 0, 0.5]);
        const offset = mass * length * length / 2;
        close(c.mass, 2 * mass, `${name} mass`, 1e-12);
        [2 * ix + offset, 2 * iy, 2 * iz + offset].forEach((x, k) => close(c.inertia[k][k], x, `${name} inertia ${k}`, 1e-12));
    }
}
// The front and rear bars differ.
assert.notEqual(models.json(classes[0][0]), models.json(classes[1][0]));

for (const [variant, element, length, velocity, force] of forces) {
    const d = JSON.parse(models.json(classes[variant][0]));
    // The single wishbone has one spring-damper, sampled as elements 0 and 1.
    const law = JSON.stringify(element === 0 && d.Spring ? d.Spring : d.Shock);
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ fixed: true });
    const b = world.addBody({ mass: 1, position: [0, 0, length] });
    world.setVelocity(b, [0, 0, velocity]);
    const id = world.addTsda(a, b, [0, 0, 0], [0, 0, 0], law);
    const state = world.springState(id);
    close(state.length, length, "sample length", 1e-12);
    close(state.force, force, `${classes[variant][0]} element ${element} at ${length} m, ${velocity} m/s`, 1e-12);
}
assert.equal(forces.length, 287);

// jeep::Cherokee builds the simple-map engine and transmission and shaft brakes for every option; the contact
// mesh of a rigid tire is refused and leaves the world empty.
{
    const s = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    assert.throws(() => s.addVehicleModel("Cherokee", { tire: "rigidMesh" }), RangeError);
    const car = s.addVehicleModel("Cherokee", { brake: "simple", tire: "pac02", position: [0, 0, 0.5] });
    assert.deepEqual(car.brakes, [null, null, null, null]);
    assert.equal(car.simplePowertrain().gear, 1);
    car.synchronize({ braking: 0.25 });
    const quarter = car.brakeTorques();
    car.synchronize({ braking: 1 });
    car.brakeTorques().forEach((t, i) => assert.ok(t > 0 && Math.abs(quarter[i] - 0.25 * t) <= 1e-12 * t));
}

// Cherokee_Vehicle of jeep.tsv against the compiled vehicle after Initialize (models-cars2-vehicle.csv).
{
    const [row] = await read("models-cars2-vehicle.csv");
    const d = JSON.parse(models.json("Cherokee_Vehicle")), s = d["Steering Subsystems"][0];
    const driven = d.Driveline["Suspension Indexes"];
    const values = [...d.Axles[0]["Suspension Location"], ...d.Axles[1]["Suspension Location"], ...s.Location,
        ...s.Orientation, d.Wheelbase, d["Minimum Turning Radius"], rad(d["Maximum Steering Angle (deg)"]),
        d.Axles.length, driven.length, ...driven];
    assert.equal(values.length, row.length);
    values.forEach((x, i) => close(x, row[i], `Cherokee_Vehicle value ${i}`));
}

const xwd = models.json("Gator_SimpleDriveline");
assert.equal(drive.length, 17);
for (const [k, left, right, torque, speed, tl, tr, undriven] of drive) {
    const [l, r] = k === 16 ? drive[15].slice(1, 3) : [left, right];
    const bench = await createShaftCoupledSystem(module, [0, 0, 0]);
    const shafts = [bench.train.addShaft({ speed: l }), bench.train.addShaft({ speed: r })];
    const line = bench.addSimpleDriveline(shafts, xwd);
    if (k === 16) {
        line.synchronize(drive[15][3]);
        line.disconnect();
    }
    line.synchronize(torque);
    const info = line.info();
    assert.equal(info.template, "SimpleDrivelineXWD");
    assert.deepEqual([info.numDrivenAxles, info.maxBias.length], [1, 1]);
    close(info.outputDriveshaftSpeed, speed, `case ${k} speed`, 1e-12);
    info.spindleTorques.forEach((x, i) => close(x, [tl, tr][i], `case ${k} torque ${i}`, 1e-12));
    assert.equal(undriven, 0);
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
