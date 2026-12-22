// CityBus_LeafspringAxle against the description that createVehicleModels
// returns through Wasm: the same CSVs as models_leafsprings.rs. Generator:
// src/tests/rust/models-leafsprings.sh.
// Geometry: addLeafspringAxle on a fixed chassis puts the spindles at their
// COM point, mirrored in Y on the right side, and the axle tube at its COM,
// and adds the masses of the two spindles and the tube to the world. The
// spring and shock lengths at installation are the distances between their
// hardpoints.
// Forces: the Spring and Shock objects of the description are installed by
// addTsda between a fixed body and a free body at the sampled length, moving
// apart at the sampled speed; springState gives the force, which must be that
// of the class (column 5), with the stop curve of CityBus_SpringForceRear in
// the port keys. Column 6, the force of the C++ template, is not compared.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));
const [row] = await read("models-leafsprings.csv"), forces = await read("models-leafsprings-forces.csv");
assert.equal(row.length, 34);
const tolerance = 1e-12, json = models.json("CityBus_LeafspringAxle");
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const distance = (a, b) => Math.hypot(...a.map((x, k) => x - b[k]));

const v = row.slice(1);
const system = await createShaftCoupledSystem(module, [0, 0, 0]);
const { world } = system;
const chassis = world.addBody({ fixed: true });
const bare = world.massProperties().mass;
const axle = system.addLeafspringAxle(chassis, json);
const [left, right] = axle.spindles, spindle = v.slice(1, 4);
world.state(left).position.forEach((x, k) => close(x, spindle[k], `left spindle ${k}`));
world.state(right).position.forEach((x, k) => close(x, k === 1 ? -spindle[k] : spindle[k], `right spindle ${k}`));
world.state(axle.tube).position.forEach((x, k) => close(x, v[10 + k], `tube ${k}`));
close(world.massProperties().mass - bare, 2 * v[0] + v[9], "mass");
// Spring chassis and axle points at 17 and 20, shock at 23 and 26.
for (const [ids, at] of [[axle.springs, 17], [axle.shocks, 23]]) {
    const length = distance(v.slice(at, at + 3), v.slice(at + 3, at + 6));
    for (const id of ids) close(world.springState(id).length, length, `element ${at}`);
}

const d = JSON.parse(json), laws = [JSON.stringify(d.Spring), JSON.stringify(d.Shock)];
let gaps = 0;
for (const [, element, length, velocity, cls, template] of forces) {
    const w = await createSystem(module, [0, 0, 0]);
    const a = w.addBody({ fixed: true });
    const b = w.addBody({ mass: 1, position: [0, 0, length] });
    w.setVelocity(b, [0, 0, velocity]);
    const state = w.springState(w.addTsda(a, b, [0, 0, 0], [0, 0, 0], laws[element]));
    close(state.velocity, velocity, "sample velocity");
    close(state.force, cls, `element ${element} at ${length} m, ${velocity} m/s`);
    if (Math.abs(cls - template) > tolerance * Math.max(1, Math.abs(cls))) gaps++;
}
assert.equal(forces.length, 65);
console.log(`${count} values, largest relative error ${worst.toExponential(2)}; ${gaps} samples where the C++ template differs`);
