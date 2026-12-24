// The subsystem classes of the family tables bmw.tsv, ... against the descriptions that createVehicleModels returns
// through Wasm: the same CSVs as models_cars2.rs. Generator: src/tests/rust/models-cars2.sh.
// Values: each row is read back from the JSON description (angles converted from degrees, the strut track as twice
// the spindle offset, the shock rest length 0 of a damper). The anti-roll bars are also installed by addAntirollBar
// between two support bodies of a fixed chassis: the composite of antirollInertia gives the arm mass and inertia.
// Forces: the Spring and Shock objects of each description are installed by addTsda between a fixed body and a free
// body at the sampled length, moving apart at the sampled speed; springState gives the force of the class.
// Tolerance, declared before the comparison: 1e-15 relative to max(1, |value|) for the values, 1e-12 for the
// forces and the installed inertias.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const classes = [["BMW_E90_AntiRollBarFront", 0], ["BMW_E90_AntiRollBarRear", 0], ["BMW_E90_MacPhersonStrut", 1]];
const counts = [10, 69];
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(t => t.trim().split("\n").map(line => line.split(",").map(Number)));
const rows = await read("models-cars2.csv"), forces = await read("models-cars2-forces.csv");
let worst = 0, count = 0;
const close = (actual, expected, label, tolerance = 1e-15) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const rad = deg => deg * Math.PI / 180;

function described(kind, d) {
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
    const law = JSON.stringify(element === 0 ? d.Spring : d.Shock);
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ fixed: true });
    const b = world.addBody({ mass: 1, position: [0, 0, length] });
    world.setVelocity(b, [0, 0, velocity]);
    const id = world.addTsda(a, b, [0, 0, 0], [0, 0, 0], law);
    const state = world.springState(id);
    close(state.length, length, "sample length", 1e-12);
    close(state.force, force, `${classes[variant][0]} element ${element} at ${length} m, ${velocity} m/s`, 1e-12);
}
assert.equal(forces.length, 28);
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
