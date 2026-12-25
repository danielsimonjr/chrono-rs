// The axle classes of the MAN trucks (MAN_5t_BellcrankSolid3LinkAxle, MAN_5t_Solid3LinkAxle,
// MAN_7t_Solid3LinkAxle, MAN_10t_Front1Axle, MAN_10t_Front2Axle) against the descriptions that
// createVehicleModels returns through Wasm: the same CSVs as models_man.rs. Generator:
// src/tests/rust/models-man.sh.
// Geometry: every value of the class stands in the description, and addTruckAxle on a fixed chassis puts the
// spindles, the axle tube and the knuckles at their centers of mass (mirrored in Y on the right side), adds the
// masses of all bodies and mounts the springs and shocks between their hardpoints.
// Forces: the Spring and Shock objects of the description are installed by addTsda between a fixed body and a
// free body at the sampled length, moving apart at the sampled speed; springState gives the force.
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
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
