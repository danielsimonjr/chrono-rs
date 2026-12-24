// The reduced double wishbone classes of the HMMWV, mrole and Generic models against the descriptions that
// createVehicleModels returns through Wasm: the same CSV as models_reduced.rs. Generator:
// src/tests/rust/models-reduced.sh. addReducedAxle on a fixed chassis puts the spindles and uprights
// at their COM, mirrored in Y on the right side, adds their masses to the world, and installs the
// shock between its hardpoints; springState gives its length and the force of the description,
// which at rest is the rate times the compression from the free length.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const rows = (await readFile(new URL("models-reduced.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const classes = ["HMMWV_DoubleWishboneReducedFront", "HMMWV_DoubleWishboneReducedRear",
    "mrole_DoubleWishboneReducedFront", "mrole_DoubleWishboneReducedRear", "Generic_DoubleWishboneReducedFront",
    "Generic_DoubleWishboneReducedRear"];
assert.equal(rows.length, classes.length);
const tolerance = 1e-12;
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const distance = (a, b) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]) ** 2, 0));

for (const row of rows) {
    assert.equal(row.length, 55);
    const [variant, kind, ...v] = row, name = classes[variant];
    assert.equal(kind, 0);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const chassis = world.addBody({ fixed: true });
    const bare = world.massProperties().mass;
    const axle = system.addReducedAxle(chassis, models.json(name));
    // Spindle mass and COM at 0 and 1, upright mass and COM at 9 and 10.
    for (const [ids, at] of [[axle.spindles, 1], [axle.uprights, 10]]) {
        const com = v.slice(at, at + 3);
        world.state(ids[0]).position.forEach((x, k) => close(x, com[k], `${name} left ${at} ${k}`));
        world.state(ids[1]).position.forEach((x, k) => close(x, k === 1 ? -com[k] : com[k], `${name} right ${at} ${k}`));
    }
    close(world.massProperties().mass - bare, 2 * (v[0] + v[9]), `${name} mass`);
    close(axle.track, 2 * v[2], `${name} track`);
    // Shock chassis and upright points at 41 and 44; free length, rate and damping at 50 to 52.
    const length = distance(v.slice(41, 44), v.slice(44, 47)), [free, rate] = v.slice(50, 52);
    for (const id of axle.shocks) {
        const state = world.springState(id);
        close(state.length, length, `${name} shock length`);
        close(state.force, rate * (free - length), `${name} shock force`);
    }
}
console.log(`${count} values, largest relative error ${worst.toExponential(2)}`);
