// Replay the EngineSimpleMap and AutomaticTransmissionSimpleMap classes of the
// HMMWV, Sedan and CityBus models through Wasm: the same CSV as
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
const variants = ["HMMWV", "Sedan", "CityBus"];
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
            const name = variants[variant];
            power = await createPowertrain(module, models.json(`${name}_EngineSimpleMap`),
                models.json(`${name}_AutomaticTransmissionSimpleMap`));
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
    assert.deepEqual(seen, [0, 1, 2]);
    console.log(`${file}: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
}
assert.throws(() => models.json("Sedan_EngineShafts"),
    { name: "RangeError", message: /^unknown vehicle model entry/ });
