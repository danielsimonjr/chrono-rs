// Replay the EngineSimpleMap, EngineSimple and AutomaticTransmissionSimpleMap classes of the ARTcar,
// BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Kraz, MTV
// and Unimog U401 models, then of the HMMWV, MAN, mrole and UAZBUS models, through Wasm: the same CSV as
// models_powertrain.rs. Generator: src/tests/rust/models-powertrain.sh. Each pair
// is built from the descriptions that createVehicleModels returns.
// Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|);
// gears exactly. The descriptions hold speeds in RPM, as the templates read them.
// models-powertrain-shift.csv holds rows 1e-9 (relative) on each side of every shift point.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPowertrain, createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
// Engine and transmission classes of each variant, in the order of the generator.
const variants = [
    ["ARTcar_EngineSimpleMap", "ARTcar_AutomaticTransmissionSimpleMap"],
    ["BMW_E90_EngineSimpleMap", "BMW_E90_AutomaticTransmissionSimpleMap"],
    ["CityBus_EngineSimpleMap", "CityBus_AutomaticTransmissionSimpleMap"],
    ["FEDA_EngineSimpleMap", "FEDA_AutomaticTransmissionSimpleMap"],
    ["Gator_EngineSimple", "Gator_AutomaticTransmissionSimple"],
    ["Gator_EngineSimpleMap", "Gator_AutomaticTransmissionSimpleMap"],
    ["G500_EngineSimpleMap", "G500_AutomaticTransmissionSimpleMap"],
    ["Generic_EngineSimpleMap", "Generic_AutomaticTransmissionSimpleMap"],
    ["Generic_EngineSimple", "Generic_AutomaticTransmissionSimpleMap"],
    ["HMMWV_EngineSimpleMap", "HMMWV_AutomaticTransmissionSimpleMap"],
    ["Cherokee_EngineSimpleMap", "Cherokee_AutomaticTransmissionSimpleMap"],
    ["Sedan_EngineSimpleMap", "Sedan_AutomaticTransmissionSimpleMap"],
    ["Kraz_tractor_EngineSimpleMap", "Kraz_tractor_AutomaticTransmissionSimpleMap"],
    ["FMTV_EngineSimpleMap", "FMTV_AutomaticTransmissionSimpleMap"],
    ["FMTV_EngineSimple", "FMTV_AutomaticTransmissionSimple"],
    ["U401_EngineSimpleMap", "U401_AutomaticTransmissionSimpleMap"],
    // Block of the HMMWV, MAN, mrole and UAZBUS pairs.
    ["HMMWV_EngineSimple", "HMMWV_AutomaticTransmissionSimpleMap"],
    ["MAN_5t_EngineSimpleMap", "MAN_5t_AutomaticTransmissionSimpleMap"],
    ["MAN_5t_EngineSimple", "MAN_5t_AutomaticTransmissionSimple"],
    ["MAN_7t_EngineSimpleMap", "MAN_7t_AutomaticTransmissionSimpleMap"],
    ["MAN_7t_EngineSimple", "MAN_7t_AutomaticTransmissionSimple"],
    ["mrole_EngineSimpleMap", "mrole_AutomaticTransmissionSimpleMap"],
    ["mrole_EngineSimple", "mrole_AutomaticTransmissionSimpleMap"],
    ["UAZBUS_EngineSimpleMap", "UAZBUS_AutomaticTransmissionSimpleMap"],
    ["HMMWV_EngineSimple", "HMMWV_AutomaticTransmissionSimpleCVT"],
];
const modes = ["forward", "neutral", "reverse"];
for (const file of ["models-powertrain.csv", "models-powertrain-shift.csv"]) {
    const rows = (await readFile(new URL(file, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    let variant = -1, power, worst = 0;
    const seen = [];
    for (const [n, row] of rows.entries()) {
        assert.equal(row.length, 10, `row ${n}`);
        if (row[0] !== variant) {
            variant = row[0];
            seen.push(variant);
            const [engine, gearbox] = variants[variant];
            power = await createPowertrain(module, models.json(engine), models.json(gearbox));
        }
        const [, , mode, throttle, speed, gear] = row;
        const out = power.synchronize(speed, throttle, modes[mode]);
        assert.equal(out.gear, gear, `${variants[variant]} row ${n}: gear`);
        [out.ratio, out.motorSpeed, out.motorTorque, out.shaftTorque].forEach((a, i) => {
            const e = row[6 + i];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst = Math.max(worst, error);
            assert.ok(error < 1e-11, [variants[variant], n, 6 + i, a, e].join(" "));
        });
    }
    // The one-gear boxes of ARTcar, Gator_AutomaticTransmissionSimple, FMTV_AutomaticTransmissionSimple,
    // MAN_5t_AutomaticTransmissionSimple and MAN_7t_AutomaticTransmissionSimple (variants 0, 4, 14, 18 and
    // 20) and the HMMWV CVT (variant 24) have no shift points to probe.
    const expected = variants.map((_, i) => i)
        .filter(i => file === "models-powertrain.csv" || ![0, 4, 14, 18, 20, 24].includes(i));
    assert.deepEqual(seen, expected);
    console.log(`${file}: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
}
assert.throws(() => models.json("Sedan_EngineShafts"),
    { name: "RangeError", message: /^unknown vehicle model entry/ });

// The shaft classes of the Duro, FMTV and Generic (models-powertrain-shafts.csv): every number of their descriptions against
// the class, engine map speeds converted from RPM, then each pair installed and driven.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
const shaftRows = (await readFile(new URL("models-powertrain-shafts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(shaftRows.length, 8);
const rpm = 2 * Math.PI / 60;
const flat = (map, scale = 1) => [map.length, ...map.flatMap(([x, y]) => [x * scale, y])];
let worstShaft = 0;
const compare = (actual, expected, label) => {
    assert.equal(actual.length, expected.length, label);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
        worstShaft = Math.max(worstShaft, error);
        assert.ok(error < 1e-12, [label, i, a, expected[i]].join(" "));
    });
};
// Rows: 0 and 1 the Duro engine and gearbox, 2 the FMTV engine, 3 the FMTV gearbox as compiled, 4 the FMTV gearbox
// with the capacity factor map of its data file, which the description holds, 5 and 6 the Generic engine and gearbox, 7 the
// Generic manual gearbox.
const gearbox = (t, row, label) => {
    const g = t["Gear Box"], c = t["Torque Converter"];
    compare([t["Transmission Block Inertia"], t["Input Shaft Inertia"], t["Motorshaft Inertia"], t["Driveshaft Inertia"],
        g["Reverse Gear Ratio"], g["Forward Gear Ratios"].length, ...g["Forward Gear Ratios"], g["Upshift RPM"],
        g["Downshift RPM"], g["Shift Latency"], ...flat(c["Capacity Factor Map"]), ...flat(c["Torque Ratio Map"])],
        shaftRows[row].slice(1), label);
};
for (const [k, prefix] of ["Duro", "FMTV", "Generic"].entries()) {
    const e = JSON.parse(models.json(`${prefix}_EngineShafts`)), t = JSON.parse(models.json(`${prefix}_AutomaticTransmissionShafts`));
    const box = [1, 4, 6][k];
    const engineRow = [0, 2, 5][k];
    assert.deepEqual([shaftRows[engineRow][0], shaftRows[box][0]], [engineRow, box]);
    compare([e["Motor Block Inertia"], e["Motorshaft Inertia"], ...flat(e["Torque Map"], rpm), ...flat(e["Losses Map"], rpm)],
        shaftRows[engineRow].slice(1), `${prefix} engine`);
    gearbox(t, box, `${prefix} gearbox`);
}
gearbox(JSON.parse(models.compiledJson("FMTV_AutomaticTransmissionShafts", true)), 3, "FMTV gearbox as compiled");
{
    // Row 7: Generic_ManualTransmissionShafts, inertias, gears and clutch torque limit.
    const t = JSON.parse(models.json("Generic_ManualTransmissionShafts")), g = t["Gear Box"];
    assert.equal(shaftRows[7][0], 7);
    compare([t["Transmission Block Inertia"], t["Input Shaft Inertia"], t["Motorshaft Inertia"], t["Driveshaft Inertia"],
        g["Reverse Gear Ratio"], g["Forward Gear Ratios"].length, ...g["Forward Gear Ratios"], t["Clutch Torque Limit"]],
        shaftRows[7].slice(1), "Generic manual gearbox");
}
console.log(`shaft classes: largest relative error ${worstShaft.toExponential(2)}`);
const drive = async (engine, gearbox, steps = 50) => {
    const system = await createShaftCoupledSystem(module);
    const chassis = system.world.addBody({ fixed: true });
    const shaft = system.train.addShaft({ inertia: 5 });
    const p = system.addShaftPowertrain(chassis, shaft, engine, gearbox);
    assert.notEqual(p.converter, null);
    system.controlShaftPowertrain(p, 1, "auto");
    for (let i = 0; i < steps; i++) system.step(0.001);
    return system.train.state(shaft).speed;
};
assert.ok(await drive(models.json("Duro_EngineShafts"), models.json("Duro_AutomaticTransmissionShafts")) > 0);
assert.ok(await drive(models.json("Generic_EngineShafts"), models.json("Generic_AutomaticTransmissionShafts")) > 0);
// FMTV_AutomaticTransmissionShafts.cpp fills its capacity factor map with the engine torque map (speeds of -10.5 to
// 283 rad/s, factors 200 to -400), which reads 200 to 202 over the speed ratios 0 to 1: the converter passes about
// (speed / 200)^2 N.m. Both maps run for 200 steps; the compiled one turns the output shaft far less.
const fmtvDefault = await drive(models.json("FMTV_EngineShafts"), models.json("FMTV_AutomaticTransmissionShafts"), 200);
const fmtvCompiled = await drive(models.json("FMTV_EngineShafts"),
    models.compiledJson("FMTV_AutomaticTransmissionShafts", true), 200);
assert.ok(fmtvDefault > 0 && fmtvCompiled >= 0 && fmtvCompiled < 0.01 * fmtvDefault, `${fmtvDefault} ${fmtvCompiled}`);
console.log(`shaft powertrains: Duro, FMTV and FMTV as compiled driven; output speed after 200 steps ${fmtvDefault.toExponential(3)} and ${fmtvCompiled.toExponential(3)} rad/s`);
