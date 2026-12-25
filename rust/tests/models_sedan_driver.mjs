// Sedan_AIDriver and Sedan_BrakeShafts through Wasm, on the table and with the tolerance of rust/tests/models_sedan_driver.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAiDriver, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("models-sedan-driver.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const TOLERANCE = 0;
let worst = 0;
const near = (a, b) => {
    assert.ok(Math.abs(a - b) <= TOLERANCE, `${a} against ${b}`);
    worst = Math.max(worst, Math.abs(a - b));
};
const frame = speed => ({ position: [0, 0, 0.5], rotation: [1, 0, 0, 0], velocity: [speed, 0, 0] });
const make = () => createAiDriver(module, { model: "Sedan_AIDriver" });
const drivers = [await make(), await make()];
const steer = await make();
const models = await createVehicleModels(module);
for (const r of rows) {
    if (r[0] === 0) {
        const brake = JSON.parse(models.json("Sedan_BrakeShafts"));
        assert.deepEqual([brake["Maximum Torque"], brake["Shaft Inertia"]], r.slice(1));
    } else if (r[0] === 1) {
        steer.synchronize(1, 0, r[1], r[2]);
        near(steer.advance(frame(0), 0.1).inputs.steering, r[3]);
    } else {
        const driver = drivers[r[0] - 2];
        driver.synchronize(r[1], r[2], r[3], r[4]);
        const { inputs } = driver.advance(frame(r[6]), r[5]);
        near(inputs.steering, r[7]);
        near(inputs.throttle, r[8]);
        near(inputs.brake, r[9]);
    }
}
assert.equal(rows.length, 61);

await assert.rejects(createAiDriver(module, { model: "BMW_AIDriver" }), RangeError);
await assert.rejects(createAiDriver(module, { model: "Sedan_AIDriver", json: "{}" }), RangeError);
const fresh = await make();
assert.throws(() => fresh.synchronize(0.1, 1, NaN, 0), RangeError);
assert.throws(() => fresh.synchronize(0.1, Infinity, 0, 0), RangeError);
assert.equal(fresh.advance(frame(0), 0.1).targetSpeed, 0);
assert.ok(worst <= TOLERANCE);
console.log(`models_sedan_driver.mjs passed: largest error ${worst}`);
