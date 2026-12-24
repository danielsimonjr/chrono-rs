// Generic_MultiLink and Sedan_MultiLink against the descriptions that createVehicleModels returns
// through Wasm: the same CSVs as models_multilink.rs. Generator:
// src/tests/rust/models-multilink.sh.
// Geometry: addMultiLink on a fixed chassis
// puts the spindles, uprights, upper arms, lateral links and trailing links at
// their COM points, mirrored in Y on the right side, and adds twice their
// masses to the world. The spring and shock lengths at installation are the
// distances between their hardpoints.
// Forces: the Spring and Shock objects of the description are installed by
// addTsda between a fixed body and a free body at the sampled length, moving
// apart at the sampled speed; springState gives the force of the class.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));
const rows = await read("models-multilink.csv"), forces = await read("models-multilink-forces.csv");
const classes = ["Generic_MultiLink", "Sedan_MultiLink"];
assert.equal(rows.length, classes.length);
const tolerance = 1e-12;
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const distance = (a, b) => Math.hypot(...a.map((x, k) => x - b[k]));

for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 97);
    assert.equal(row[0], n);
    const v = row.slice(1), json = models.json(classes[n]);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const chassis = world.addBody({ fixed: true });
    const bare = world.massProperties().mass;
    const axle = system.addMultiLink(chassis, json);
    // Offsets of mass and COM: spindle 0, upright 9, upper arm 17, lateral 34, trailing link 54.
    let mass = 0;
    for (const [[left, right], at] of [[axle.spindles, 0], [axle.uprights, 9], [axle.upper, 17],
        [axle.lateral, 34], [axle.trailing, 54]]) {
        const com = v.slice(at + 1, at + 4);
        world.state(left).position.forEach((x, k) => close(x, com[k], `left ${at} ${k}`));
        world.state(right).position.forEach((x, k) => close(x, k === 1 ? -com[k] : com[k], `right ${at} ${k}`));
        mass += 2 * v[at];
    }
    close(world.massProperties().mass - bare, mass, "mass");
    // Spring chassis and link points at 80 and 83, shock at 86 and 89.
    for (const [ids, at] of [[axle.springs, 80], [axle.shocks, 86]]) {
        const length = distance(v.slice(at, at + 3), v.slice(at + 3, at + 6));
        for (const id of ids) close(world.springState(id).length, length, `element ${at}`);
    }
}

const laws = classes.map(name => {
    const d = JSON.parse(models.json(name));
    return [JSON.stringify(d.Spring), JSON.stringify(d.Shock)];
});
for (const [variant, element, length, velocity, cls, template] of forces) {
    assert.equal(cls, template);
    const w = await createSystem(module, [0, 0, 0]);
    const a = w.addBody({ fixed: true });
    const b = w.addBody({ mass: 1, position: [0, 0, length] });
    w.setVelocity(b, [0, 0, velocity]);
    const state = w.springState(w.addTsda(a, b, [0, 0, 0], [0, 0, 0], laws[variant][element]));
    close(state.velocity, velocity, "sample velocity");
    close(state.force, cls, `element ${element} at ${length} m, ${velocity} m/s`);
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
