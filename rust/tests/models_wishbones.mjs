// The double wishbone classes of the BMW E90, Generic, HMMWV and Sedan models against the
// descriptions that createVehicleModels returns through Wasm: the same CSVs as
// models_wishbones.rs. Generator: src/tests/rust/models-wishbones.sh.
// Geometry: addDoubleWishbone on a fixed chassis puts the spindles, uprights
// and control arms at their COM points, mirrored in Y on the right side, and
// adds twice their masses to the world. The spring and shock lengths at
// installation are the distances between their hardpoints.
// Forces: the Spring and Shock objects of each description are installed by
// addTsda between a fixed body and a free body at the sampled length, moving
// apart at the sampled speed; springState gives the force, which must be that
// of the class (column 5), with the port keys for the stop curves of
// Sedan_DoubleWishbone and for HMMWV_ShockForce. Column 6, the force of the
// C++ template, is not compared.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const classes = ["BMW_E90_DoubleWishbone",
    "Generic_DoubleWishbone", "Generic_DoubleWishboneFront", "Generic_DoubleWishboneRear", "HMMWV_DoubleWishboneFront",
    "HMMWV_DoubleWishboneRear", "Sedan_DoubleWishbone"];
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));
const rows = await read("models-wishbones.csv"), forces = await read("models-wishbones-forces.csv");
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
    assert.equal(row.length, 89, `row ${n}`);
    const v = row.slice(1), name = classes[row[0]];
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const chassis = world.addBody({ fixed: true });
    const bare = world.massProperties().mass;
    const axle = system.addDoubleWishbone(chassis, models.json(name));
    // Offsets of mass and COM: spindle 0 and 1, upright 9 and 10, upper arm 20 and 21, lower arm 40 and 41.
    const parts = [[axle.spindles, 0], [axle.uprights, 9], [axle.upper, 20], [axle.lower, 40]];
    let mass = 0;
    for (const [[left, right], at] of parts) {
        const com = v.slice(at + 1, at + 4);
        world.state(left).position.forEach((x, k) => close(x, com[k], `${name} left ${at} ${k}`));
        world.state(right).position.forEach((x, k) => close(x, k === 1 ? -com[k] : com[k], `${name} right ${at} ${k}`));
        mass += 2 * v[at];
    }
    // Tierod bodies (flag at 60, mass at 61; zero without them, as for the HMMWV).
    assert.equal(v[60] === 1, v[61] > 0, `${name} tierod flag`);
    mass += 2 * v[61];
    close(world.massProperties().mass - bare, mass, `${name} mass`);
    // Spring chassis and arm points at 72 and 75, shock at 78 and 81.
    for (const [ids, at] of [[axle.springs, 72], [axle.shocks, 78]]) {
        const length = distance(v.slice(at, at + 3), v.slice(at + 3, at + 6));
        for (const id of ids) close(world.springState(id).length, length, `${name} element ${at}`);
    }
}

const laws = classes.map(name => {
    const d = JSON.parse(models.json(name));
    return [JSON.stringify(d.Spring), JSON.stringify(d.Shock)];
});
let gaps = 0;
for (const [variant, element, length, velocity, cls, template] of forces) {
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ fixed: true });
    const b = world.addBody({ mass: 1, position: [0, 0, length] });
    world.setVelocity(b, [0, 0, velocity]);
    const id = world.addTsda(a, b, [0, 0, 0], [0, 0, 0], laws[variant][element]);
    const state = world.springState(id);
    close(state.length, length, "sample length");
    close(state.velocity, velocity, "sample velocity");
    close(state.force, cls, `${classes[variant]} element ${element} at ${length} m, ${velocity} m/s`);
    if (Math.abs(cls - template) > tolerance * Math.max(1, Math.abs(cls))) gaps++;
}
assert.equal(forces.length, 590);
// The port keys are rejected when incomplete, mixed or out of order.
{
    const world = await createSystem(module, [0, 0, 0]);
    const a = world.addBody({ fixed: true }), b = world.addBody({ mass: 1, position: [0, 0, 0.4] });
    // The banded shock of the HMMWV front and the spring with stop tables of the Sedan.
    const banded = laws[classes.indexOf("HMMWV_DoubleWishboneFront")][1];
    const shock = JSON.parse(banded), spring = JSON.parse(laws[classes.indexOf("Sedan_DoubleWishbone")][0]);
    const bad = [{ ...shock, "Bumpstop Minimum Length": 1 }, { ...shock, "Damping Coefficient": 1 },
        { ...spring, "Rebound Stop Curve Data": undefined }, { ...spring, "Bump Stop Curve Data": [[0, 0], [0, 1]] }];
    for (const law of bad) assert.throws(() => world.addTsda(a, b, [0, 0, 0], [0, 0, 0], JSON.stringify(law)));
    world.addTsda(a, b, [0, 0, 0], [0, 0, 0], banded);
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}; ${gaps} samples where the C++ template differs`);
