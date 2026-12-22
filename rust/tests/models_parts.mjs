// The chassis, wheel and simple brake classes of the HMMWV, Sedan and CityBus
// models against the descriptions that createVehicleModels returns through Wasm:
// the same CSV as models_parts.rs. Generator: src/tests/rust/models-parts.sh.
// Each chassis and wheel description is also mounted with addChassis and addWheel.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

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
        const [xx, yy, zz] = c["Moments of Inertia"], [xy, xz, yz] = c["Products of Inertia"];
        actual = [c.Mass, ...c["Centroidal Frame"].Location, xx, xy, xz, xy, yy, yz, xz, yz, zz,
            ...d["Driver Position"].Location, ...d["Driver Position"].Orientation, ...d["Rear Connector Location"]];
        const world = await createSystem(module, [0, 0, -9.81]);
        const handles = world.addChassis(json);
        assert.ok(Number.isInteger(handles.body), classes[variant]);
    } else if (kind === 1) {
        actual = [d.Mass, ...d.Inertia, d.Visualization.Radius, d.Visualization.Width];
        const world = await createSystem(module, [0, 0, -9.81]);
        const id = world.addBody({ mass: 10, position: [0, 0, 1] });
        assert.ok(Number.isInteger(world.addWheel(id, json)), classes[variant]);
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
