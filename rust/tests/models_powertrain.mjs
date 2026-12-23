// Replay the EngineSimpleMap, EngineSimple and AutomaticTransmissionSimpleMap classes of the ARTcar,
// BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee, Sedan, MAN, mrole and UAZBUS models through Wasm: the same CSV as
// models_powertrain.rs. Generator: src/tests/rust/models-powertrain.sh. Each pair
// is built from the descriptions that createVehicleModels returns.
// Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|);
// gears exactly. The descriptions hold speeds in RPM, as the templates read them.
// models-powertrain-shift.csv holds rows 1e-9 (relative) on each side of every shift point.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPowertrain, createVehicleModels } from "../web/chrono.mjs";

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
    // The one-gear boxes of ARTcar, Gator_AutomaticTransmissionSimple, MAN_5t_AutomaticTransmissionSimple
    // and MAN_7t_AutomaticTransmissionSimple (variants 0, 4, 14 and 16) and the HMMWV CVT (variant 20)
    // have no shift points to probe.
    const expected = variants.map((_, i) => i)
        .filter(i => file === "models-powertrain.csv" || ![0, 4, 14, 16, 20].includes(i));
    assert.deepEqual(seen, expected);
    console.log(`${file}: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
}
assert.throws(() => models.json("Sedan_EngineShafts"),
    { name: "RangeError", message: /^unknown vehicle model entry/ });
