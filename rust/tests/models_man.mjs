// The axle classes of the MAN trucks (MAN_5t_BellcrankSolid3LinkAxle, MAN_5t_Solid3LinkAxle,
// MAN_7t_Solid3LinkAxle, MAN_10t_Front1Axle, MAN_10t_Front2Axle) against the descriptions that
// createVehicleModels returns through Wasm: the same CSVs as models_man.rs. Generator:
// src/tests/rust/models-man.sh.
// Geometry: every value of the class stands in the description, and addTruckAxle on a fixed chassis puts the
// spindles, the axle tube and the knuckles at their centers of mass (mirrored in Y on the right side), adds the
// masses of all bodies and mounts the springs and shocks between their hardpoints.
// Forces: the Spring and Shock objects of the description are installed by addTsda between a fixed body and a
// free body at the sampled length, moving apart at the sampled speed; springState gives the force.
// Vehicles: MAN_5t_Vehicle, MAN_7t_Vehicle and MAN_10t_Vehicle with each brake type and driveline, installed by
// addMultiAxleVehicle and addXwdVehicle, against models-man-vehicles.csv; LogHardpointLocations and DebugLog through
// suspensionHardpoints, suspensionQuery and suspensionViolations of the installed axles.
// Tolerance, declared before the comparison: 3e-15 relative to max(1, |value|), where the largest measured
// difference is 3.1e-16; the description exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));
const rows = await read("models-man-suspensions.csv"), forces = await read("models-man-suspensions-forces.csv");
// Classes in the order of the generator.
const classes = ["MAN_5t_BellcrankSolid3LinkAxle", "MAN_5t_Solid3LinkAxle", "MAN_7t_Solid3LinkAxle",
    "MAN_10t_Front1Axle", "MAN_10t_Front2Axle"];
assert.equal(rows.length, classes.length);
const tolerance = 3e-15;
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const distance = (a, b) => Math.sqrt(a.reduce((sum, x, k) => sum + (x - b[k]) ** 2, 0));

for (const [n, row] of rows.entries()) {
    const name = classes[n], json = models.json(name), d = JSON.parse(json), v = row.slice(1);
    assert.deepEqual([row.length, row[0]], [94, n]);
    const { Spindle: s, "Axle Tube": t, "Triangular Link": tri, "Longitudinal Link": link, Knuckle: k } = d;
    const listed = [s.Mass, s.COM, s.Inertia, s.Radius, s.Width, t.Mass, t.COM, t.Inertia, t.Radius,
        d.Spring["Location Chassis"], d.Spring["Location Axle"], d.Shock["Location Chassis"], d.Shock["Location Axle"],
        d.Axle.Inertia, d["Camber Angle (deg)"], d["Toe Angle (deg)"], d.Spring["Free Length"],
        ...[tri, link].flatMap(l => [l.Mass, l.Inertia, l["Location Chassis"], l["Location Axle"]])];
    if (k) {
        const { Bellcrank: b, Draglink: g, Tierod: r } = d;
        listed.push(k.Mass, k.Inertia, k.COM, k["Location Lower"], k["Location Upper"], k["Location Tierod"],
            b.Mass, b.Inertia, b["Location Axle"], b["Location Tierod"],
            g.Mass, g.Inertia, g["Location Steering"], g["Location Bellcrank"], r.Mass, r.Inertia);
    }
    const flat = listed.flat();
    assert.equal(flat.length, k ? 93 : 53);
    assert.deepEqual(flat, v.slice(0, flat.length), name);
    assert.ok(v.slice(flat.length).every(x => x === 0));
    assert.equal(k !== undefined, [0, 3, 4].includes(n));

    const system = await createShaftCoupledSystem(module, [0, 0, 0]), { world } = system;
    const chassis = world.addBody({ fixed: true });
    const bare = world.massProperties().mass;
    // A steered axle hangs its drag link on the steering link, a body of 1 kg here.
    const arm = k ? world.addBody({ mass: 1, position: d.Draglink["Location Steering"] }) : undefined;
    const axle = system.addTruckAxle(chassis, json, [0, 0, 0], [0, 0], arm);
    const at = (body, point, label) =>
        world.state(body).position.forEach((x, i) => close(x, point[i], `${name} ${label} ${i}`));
    const right = p => [p[0], -p[1], p[2]];
    at(axle.spindles[0], s.COM, "left spindle");
    at(axle.spindles[1], right(s.COM), "right spindle");
    at(axle.tube, t.COM, "tube");
    let mass = 2 * s.Mass + t.Mass + tri.Mass + 2 * link.Mass;
    if (k) mass += 1 + 2 * k.Mass + d.Bellcrank.Mass + d.Draglink.Mass + 2 * d.Tierod.Mass;
    close(world.massProperties().mass - bare, mass, `${name} mass`);
    for (const [ids, part] of [[axle.springs, d.Spring], [axle.shocks, d.Shock]]) {
        const length = distance(part["Location Chassis"], part["Location Axle"]);
        for (const id of ids) close(world.springState(id).length, length, `${name} length`);
    }
}

assert.equal(forces.length, 68 * classes.length);
const install = async (law, length, velocity) => {
    const w = await createSystem(module, [0, 0, 0]);
    const a = w.addBody({ fixed: true });
    const b = w.addBody({ mass: 1, position: [0, 0, length] });
    w.setVelocity(b, [0, 0, velocity]);
    return w.springState(w.addTsda(a, b, [0, 0, 0], [0, 0, 0], JSON.stringify(law)));
};
for (const [variant, element, length, velocity, force] of forces) {
    const d = JSON.parse(models.json(classes[variant]));
    const state = await install([d.Spring, d.Shock][element], length, velocity);
    close(state.velocity, velocity, "sample velocity");
    close(state.force, force, `${classes[variant]} element ${element} at ${length} m, ${velocity} m/s`);
}
// The quadratic term needs a linear one, may not be negative and does not join a curve.
const spring = JSON.parse(models.json(classes[0])).Spring;
for (const change of [{ "Spring Coefficient": undefined }, { "Quadratic Spring Coefficient": -1 },
    { "Spring Coefficient": undefined, "Spring Curve Data": [[0, 0], [1, 1]] }])
    await assert.rejects(install({ ...spring, ...change }, 0.5, 0), RangeError);

// The vehicle classes in the order of the generator, with their number of axles.
const vehicles = [["MAN_5t_Vehicle", 2], ["MAN_5t_Vehicle_Shafts", 2], ["MAN_7t_Vehicle", 3],
    ["MAN_7t_Vehicle_Shafts", 3], ["MAN_7t_Vehicle_6WD", 3], ["MAN_7t_Vehicle_6WD_Shafts", 3], ["MAN_10t_Vehicle", 4],
    ["MAN_10t_Vehicle_Shafts", 4], ["MAN_10t_Vehicle_8WD", 4], ["MAN_10t_Vehicle_8WD_Shafts", 4]];
const table = await read("models-man-vehicles.csv");
assert.equal(table.length, vehicles.length);
// Relative to max(1, |value|), as in models_man.rs.
const bounds = { mass: 4e-15, position: 7e-15, speed: 1.5e-15, length: 3e-15, force: 7e-14 };
const largest = { mass: 0, position: 0, speed: 0, length: 0, force: 0 };
const near = (kind, actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    largest[kind] = Math.max(largest[kind], error);
    assert.ok(error < bounds[kind], `${label}: ${actual} against ${expected}`);
    count++;
};
const pose = { position: [1, 2, 0.5], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)], speed: 3 };
async function placed(name, axles) {
    const text = models.json(name), parts = {};
    for (const [, part] of text.matchAll(/Input File":"([^"]+)"/g)) parts[part] = models.json(part);
    const spin = Array.from({ length: 2 * axles }, (_, i) => i + 1);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const add = /_[68]WD/.test(name) ? system.addXwdVehicle : system.addMultiAxleVehicle;
    // A wrong number of wheel speeds changes nothing.
    assert.throws(() => add(text, parts, { ...pose, spin: [...spin, 9, 10] }), name);
    assert.throws(() => system.world.state(0), RangeError);
    const car = add(text, parts, { ...pose, spin });
    assert.equal(car.suspensions.length, axles);
    return { system, world: system.world, car };
}
for (const [n, [name, axles]] of vehicles.entries()) {
    const r = table[n], { system, world, car } = await placed(name, axles);
    assert.deepEqual([r.length, r[0], r[1], car.axles.length], [54, n, axles, axles]);
    const { mass } = world.massProperties();
    for (const expected of [r[2], r[3]]) near("mass", mass / expected, 1, `${name} mass`);
    assert.deepEqual([car.wheelbase, car.minTurningRadius], r.slice(7, 9));
    assert.ok(Math.abs(car.maxSteeringAngle - r[9]) < 1e-15);
    assert.deepEqual([...car.driven, -1, -1, -1].slice(0, 4), r.slice(10, 14));
    assert.ok(car.brakes.every(b => (typeof b === "object") === (r[14] === 1)));
    const at = (body, expected, label) =>
        world.state(body).position.forEach((x, k) => near("position", x, expected[k], `${name} ${label} ${k}`));
    at(car.chassis.body, r.slice(4, 7), "chassis");
    assert.equal(car.steering.length, n < 6 ? 1 : 2);
    car.steering.forEach((s, i) => at(s.link, r.slice(16 + 3 * i, 19 + 3 * i), "steering link"));
    car.axles.forEach((axle, i) => {
        const v = r.slice(22 + 8 * i, 30 + 8 * i);
        axle.spindles.forEach((body, side) => at(body, v.slice(3 * side), "spindle"));
        axle.shafts.forEach((id, side) =>
            near("speed", system.train.state(id).speed, v[6 + side], `${name} axle ${i} side ${side}`));
    });
}
const text = async name => (await readFile(new URL(name, import.meta.url), "utf8")).trim().split("\n").map(l => l.split(","));
const points = await text("models-man-hardpoints.csv"), log = await text("models-man-debug-log.csv");
let named = 0, logged = 0;
for (const variant of [0, 2, 6]) {
    const [name, axles] = vehicles[variant], { system, world, car } = await placed(name, axles);
    const stop = id => {
        try {
            world.setVelocity(id, [0, 0, 0]);
        } catch {
            return false; // past the last body
        }
        world.setAngularVelocity(id, [0, 0, 0]);
        return true;
    };
    let bodies = 0;
    while (stop(bodies)) bodies++;
    // The chassis, a link per steering, twelve bodies per steered axle and six per other axle.
    const steered = car.steering.length;
    assert.equal(bodies, 1 + 13 * steered + 6 * (axles - steered));
    car.suspensions.forEach((handle, i) => {
        const expected = points.filter(r => Number(r[0]) === variant && Number(r[1]) === i);
        assert.deepEqual(Object.entries(system.suspensionHardpoints(handle)),
            expected.map(r => [r[3], r.slice(4).map(Number)]), `${name} axle ${i}`);
        named += expected.length;
        for (const side of [0, 1]) {
            const joints = system.suspensionViolations(handle, side);
            assert.ok(joints.length > 0 && joints.every(j => j.position < 1e-14 && j.rotation < 1e-14), name);
        }
    });
    const { body } = car.chassis, { position: p } = world.state(body);
    world.setPosition(body, [p[0] + 0.01, p[1] + 0.02, p[2] - 0.06]);
    world.setVelocity(body, [0.1, 0.2, -0.4]);
    world.setAngularVelocity(body, [0.05, -0.1, 0.02]);
    // DebugLog visits the axles 0 and 1 only and titles axle 1 "Rear"; the handles reach every axle.
    for (const [, row, axle, side, element, length, force] of log.filter(r => Number(r[0]) === variant)) {
        const i = Math.floor(row / 4), s = Math.floor(row / 2) % 2;
        assert.deepEqual([axle, side], [["Front", "Rear"][i], ["Left", "Right"][s]]);
        const entry = system.suspensionQuery(car.suspensions[i], s).tsdas[row % 2];
        assert.equal(entry.name, element);
        near("length", entry.length, Number(length), `${name} row ${row}`);
        near("force", entry.force, Number(force), `${name} row ${row}`);
        logged++;
    }
    for (const handle of car.suspensions.slice(2))
        assert.ok(system.suspensionQuery(handle, 0).tsdas.every(t => Math.abs(t.force) > 1000));
}
assert.deepEqual([named, logged], [points.length, log.length]);
console.log(Object.entries(largest).map(([k, v]) => `${k} ${v.toExponential(2)}`).join(", "));
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
