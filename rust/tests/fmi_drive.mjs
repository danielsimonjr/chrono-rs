import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFmiDrive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fmi-drive.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 64);
const d = await createFmiDrive(module);
const other = await createFmiDrive(module);
assert.throws(() => d.doStep(0, 0.001), RangeError);
assert.throws(() => d.exitInitializationMode(), RangeError);
assert.throws(() => d.setupExperiment(1, 0), RangeError);
d.setupExperiment(0, 0.064);
d.enterInitializationMode();
d.setReal("step_size", 0.001);
d.exitInitializationMode();
assert.throws(() => d.setReal("step_size", 0.01), RangeError);
assert.throws(() => d.setReal("driveshaft_speed", 5), RangeError);
assert.throws(() => d.setReal("driveshaft_torque", NaN), RangeError);
assert.throws(() => d.getReal("steering"), RangeError);
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, d.variables.length);
    for (let j = 1; j <= 5; ++j) d.setReal(d.variables[j], row[j]);
    d.doStep(i * 0.001, 0.001);
    assert.ok(Math.abs(d.time() - row[0]) < 1e-14);
    for (let j = 1; j < row.length; ++j) {
        assert.ok(Math.abs(d.getReal(d.variables[j]) - row[j]) < 1e-8, [i, d.variables[j]].join(" "));
    }
}
assert.throws(() => d.doStep(d.time(), 0.001), RangeError);
assert.ok(d.getReal("driveshaft_speed") < 0);
assert.equal(other.getReal("driveshaft_speed"), 0);
d.terminate();
assert.throws(() => d.setReal("driveshaft_torque", 0), RangeError);
d.reset();
assert.equal(d.time(), 0);
assert.equal(d.getReal("driveshaft_torque"), 0);
d.enterInitializationMode();
d.exitInitializationMode();
d.setReal("driveshaft_torque", 80);
d.doStep(0, 0.002);
assert.ok(Math.abs(d.getReal("driveshaft_speed") - rows[1][6]) < 1e-8);

for (const start of [0, 1e12]) {
    d.reset();
    const stop = start + 0.001;
    d.setupExperiment(start, stop);
    d.enterInitializationMode();
    d.exitInitializationMode();
    assert.throws(() => d.doStep(stop, 0.001), RangeError);
    assert.equal(d.time(), start);
    d.doStep(start, 0.001);
    assert.throws(() => d.doStep(stop, 1e-16), RangeError);
    assert.equal(d.time(), stop);
}
