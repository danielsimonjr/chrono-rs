// The engine and transmission classes of the M113 and Marder models against the descriptions that
// createVehicleModels returns through Wasm: the sweep of models_tracked_powertrain.rs, replayed by createPowertrain
// for each simple engine and simple-map gearbox pair. The shaft classes install as a shaft powertrain on a fixed
// chassis and turn the driveshaft forward; their parameters are compared natively, where the spec is readable.
// Generator: src/tests/rust/models-tracked-powertrain.sh.
// Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|), as models_powertrain.mjs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPowertrain, createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const TOLERANCE = 1e-11;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const pairs = [["M113_EngineSimple", "M113_AutomaticTransmissionSimple"],
    ["M113_EngineSimpleMap", "M113_AutomaticTransmissionSimpleMap"],
    ["Marder_EngineSimple", "Marder_AutomaticTransmissionSimple"],
    ["Marder_EngineSimpleMap", "Marder_AutomaticTransmissionSimpleMap"]];
const modes = ["forward", "neutral", "reverse"];
const rows = (await readFile(new URL("models-tracked-powertrain.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
let variant = -1, power, worst = 0;
const seen = [];
for (const [n, row] of rows.entries()) {
    assert.equal(row.length, 10, `row ${n}`);
    if (row[0] !== variant) {
        variant = row[0];
        seen.push(variant);
        power = await createPowertrain(module, models.json(pairs[variant][0]), models.json(pairs[variant][1]));
    }
    const [, , mode, throttle, speed, gear] = row;
    const out = power.synchronize(speed, throttle, modes[mode]);
    assert.equal(out.gear, gear, `${pairs[variant]} row ${n}: gear`);
    [out.ratio, out.motorSpeed, out.motorTorque, out.shaftTorque].forEach((a, i) => {
        const e = row[6 + i];
        const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
        worst = Math.max(worst, error);
        assert.ok(error < TOLERANCE, [pairs[variant], n, 6 + i, a, e].join(" "));
    });
}
assert.deepEqual(seen, [0, 1, 2, 3]);
console.log(`tracked powertrains: ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);

// The shaft classes of models-tracked-shafts.csv: their maps and gears in the descriptions, then each pair installed.
const shaftRows = (await readFile(new URL("models-tracked-shafts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(shaftRows.length, 8);
// The tracked pairs, then the block of the wheeled HMMWV and mrole pairs.
const shaftModels = ["M113", "Marder", "HMMWV", "mrole"];
for (const [k, prefix] of shaftModels.entries()) {
    const e = JSON.parse(models.json(`${prefix}_EngineShafts`)), r = shaftRows[2 * k];
    assert.deepEqual([e["Motor Block Inertia"], e["Motorshaft Inertia"], e["Torque Map"].length], r.slice(1, 4));
    const t = JSON.parse(models.json(`${prefix}_AutomaticTransmissionShafts`)), q = shaftRows[2 * k + 1];
    assert.deepEqual([t["Transmission Block Inertia"], t["Input Shaft Inertia"], t["Motorshaft Inertia"],
        t["Driveshaft Inertia"], t["Gear Box"]["Reverse Gear Ratio"], t["Gear Box"]["Forward Gear Ratios"].length,
        ...t["Gear Box"]["Forward Gear Ratios"]], q.slice(1, 7 + q[6]));
}
for (const prefix of shaftModels) {
    const system = await createShaftCoupledSystem(module);
    const chassis = system.world.addBody({ fixed: true });
    const drive = system.train.addShaft({ inertia: 5 });
    const p = system.addShaftPowertrain(chassis, drive, models.json(`${prefix}_EngineShafts`),
        models.json(`${prefix}_AutomaticTransmissionShafts`));
    assert.notEqual(p.converter, null);
    system.controlShaftPowertrain(p, 1, "auto");
    for (let i = 0; i < 50; i++) system.step(0.001);
    assert.ok(system.train.state(drive).speed > 0, prefix);
}
// A map gearbox is not a shafts gearbox, and an unknown name throws.
const shafts = await createShaftCoupledSystem(module);
assert.throws(() => shafts.addShaftPowertrain(shafts.world.addBody({ fixed: true }), shafts.train.addShaft({ inertia: 5 }),
    models.json("M113_EngineShafts"), models.json("M113_AutomaticTransmissionSimpleMap")));
assert.throws(() => models.json("M113_EngineShaft"), RangeError);
console.log("tracked shaft powertrains: installed and driven");
