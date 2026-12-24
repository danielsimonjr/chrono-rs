// Compare all 67 rolling vehicle outputs to the Chrono spindle assembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFmiDrive, createFmiVehicle } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rig = await createFmiVehicle(source);
// FMU_WheeledVehicle.h:69-70: a co-simulation unit without model exchange.
assert.ok(rig.isCosimulationAvailable() && !rig.isModelExchangeAvailable());
const dyno = await createFmiDrive(source);
assert.equal(dyno.variables.length, 11);
assert.throws(() => dyno.setReal("steering", 0), RangeError);
const names = rig.variables;
assert.equal(new Set(names).size, 106);
assert.equal(names[3], "wheel_FL.point.x");
assert.equal(names[38], "wheel_RR.moment.z");
assert.equal(names[53], "ref_frame.rot_dt.e3");
assert.equal(names[105], "wheel_RR.ang_vel.z");
const outputs = () => names.slice(39).map(name => rig.getReal(name));
const initial = outputs();
rig.setupExperiment(0, 0.088);
rig.enterInitializationMode();
rig.exitInitializationMode();
assert.ok(outputs().every((value, i) => value === initial[i]));
assert.throws(() => rig.setReal("steering", 1.1), RangeError);
assert.throws(() => rig.setReal("wheel_FL.force.x", NaN), RangeError);
assert.throws(() => rig.setReal("ref_frame.pos.x", 1), RangeError);
const rows = (await readFile(new URL("fmi-vehicle.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 64);
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, names.length);
    for (let j = 1; j < 39; ++j) rig.setReal(names[j], row[j]);
    if (i === 12) {
        const before = outputs();
        rig.setReal("wheel_FL.point.x", Number.MAX_VALUE);
        assert.throws(() => rig.doStep(rig.time(), i % 4 === 3 ? 0.0025 : 0.001), RangeError);
        assert.deepEqual(outputs(), before);
        rig.setReal("wheel_FL.point.x", row[3]);
    }
    rig.doStep(rig.time(), i % 4 === 3 ? 0.0025 : 0.001);
    assert.ok(Math.abs(rig.time() - row[0]) < 1e-14);
    for (let j = 1; j < names.length; ++j) {
        const v = rig.getReal(names[j]);
        assert.ok(Math.abs(v - row[j]) < 1e-10, `${i} ${names[j]}: ${v} vs ${row[j]}`);
    }
}
assert.equal(dyno.time(), 0);
assert.equal(dyno.getReal("driveshaft_speed"), 0);
assert.ok(rig.getReal("driveshaft_speed") < -1);
assert.throws(() => rig.doStep(rig.time(), 0.001), RangeError);
rig.terminate();
rig.reset();
assert.deepEqual(outputs(), initial);
