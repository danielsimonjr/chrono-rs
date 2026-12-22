// Replay the tire classes of chrono_models/vehicle through Wasm: the same CSV as
// models_tires.rs. Generator: src/tests/rust/models-tires.sh, columns in
// src/tests/rust/tire-handling-rig.h. Each tire is built from the description that
// createVehicleModels returns. The C++ sweeps contain no row with a NaN or infinity.
// Tolerance: 1e-12 relative to max(1, |value|), and for a force or a moment also relative to
// the vertical load. models_tires.rs gives the reason.
// The Pac02 tires replay the library as built (compiledQuirks).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rim = await read("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const models = await createVehicleModels(module);
const tolerance = 1e-12;

// Variant numbers of models-tires.sh.
const variants = ["HMMWV_FialaTire", "HMMWV_TMeasyTire", "HMMWV_TMsimpleTire", "HMMWV_Pac89Tire",
    "HMMWV_Pac02Tire", "Sedan_TMeasyTire", "Sedan_TMsimpleTire", "Sedan_Pac02Tire", "CityBus_TMeasyTire",
    "CityBus_Pac02Tire"];

assert.equal(models.classes().filter(c => c.name.endsWith("Tire")).length, 13);
assert.deepEqual(models.classes()[0], { vehicle: "hmmwv", name: "HMMWV_FialaTire" });
assert.throws(() => models.json("HMMWV_Unknown"), RangeError);
assert.throws(() => models.json(""), RangeError);
assert.throws(() => models.tir("hmmwv/tire/missing.tir"), RangeError);

const rows = (await read("models-tires.csv")).trim().split("\n").map(line => line.split(",").map(Number));
let variant = -1, world, id, wheel, template, radius, worst = 0;
const seen = [];
for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 26, `row ${n}`);
    assert.equal(row[10], 1, `row ${n}: the C++ gave a non-finite value`);
    if (row[0] !== variant) {
        variant = row[0];
        seen.push(variant);
        const json = models.json(variants[variant]);
        const description = JSON.parse(json);
        template = description.Template;
        world = await createSystem(module, [0, 0, -9.81]);
        id = world.addBody({ mass: 10, position: [0, 0, 0.4] });
        if (template === "FialaTire" || template === "TMeasyTire") {
            wheel = world.addWheel(id, rim, json);
            radius = description["Fiala Parameters"]?.["Unloaded Radius"];
        } else {
            const tir = description["TIR Specification File"];
            wheel = world.addHandlingWheel(id, rim, json,
                { compiledQuirks: true, ...(tir === undefined ? {} : { tir: models.tir(tir) }) });
        }
    }
    const name = variants[variant];
    const [, , dt, height, camber, vx, vy, vz, spin, mu] = row;
    world.setOrientation(id, [Math.cos(camber / 2), Math.sin(camber / 2), 0, 0]);
    world.setVelocity(id, [vx, vy, vz]);
    world.setAngularVelocity(id, [0, spin * Math.cos(camber), spin * Math.sin(camber)]);
    // The road plane sits `height` below the spindle, whatever the earlier steps moved it to.
    world.setWheelRoad(wheel, [0, 0, world.state(id).position[2] - height], [0, 0, 1], mu);
    const state = world.wheelState(wheel);
    const k = template === "FialaTire" ? world.fialaKinematics(wheel)
        : template === "TMeasyTire" ? world.tmeasyKinematics(wheel) : world.handlingKinematics(wheel);
    world.step(dt);
    const b = template === "FialaTire" ? [0, 0]
        : template === "TMeasyTire" ? world.tmeasyBristles(wheel) : world.handlingBristles(wheel);
    const actual = [state.depth, ...state.force, ...state.moment, ...b,
        template === "FialaTire" ? radius : k.effectiveRadius];
    // The C++ rig writes the slips of a loaded tire only.
    if (state.force[2] > 0) actual.push(k.longitudinalSlip, k.slipAngle, k.camber, k.internalSlip, k.internalAngle);
    else assert.deepEqual(row.slice(21), [0, 0, 0, 0, 0], `${name} row ${n}`);
    actual.forEach((a, i) => {
        const e = row[11 + i];
        // Columns 12 to 17 are the force and the moment, column 14 is the vertical force.
        const load = i >= 1 && i <= 6 ? row[14] : 0;
        const error = Math.abs(a - e) / Math.max(1, Math.abs(e), load);
        worst = Math.max(worst, error);
        assert.ok(error < tolerance, [name, n, 11 + i, a, e].join(" "));
    });
}
assert.deepEqual(seen, variants.map((_, i) => i));
console.log(`${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
