// Read the dynamic sensor JSON files through Wasm and compare the stored
// parameters exactly with the compiled ChSensorUtilsJSON, as sensor_json.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDynamicsManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(`../../data/sensor/json/generic/${name}.json`, import.meta.url), "utf8");
const rows = (await readFile(new URL("sensor-json.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const windowed = `{"Type": "Sensor", "Template": "GPS",
 "Properties": {"Update Rate": 33.3, "Lag": -0.5, "Collection Window": 0.01,
  "GPS Reference": [179.95, -12.25, 1.5], "Noise Model": {"Noise Type": "ChNoiseNone"}}}`;
const drifting = `{"Type": "Sensor", "Template": "Accelerometer",
 "Properties": {"Update Rate": 77.7, "Collection Window": 0.5,
  "Noise Model": {"Noise Type": "ChNoiseNormalDrift", "Update Rate": 77.7, "Mean": [0.1, 0.2, 0.3],
   "Standard Deviation": [0.01, 0.02, 0.03], "Bias Drift": 0.01, "Tau Drift": 0.3}}}`;
const files = [...await Promise.all(["GPS", "Accelerometer", "Gyroscope", "Magnetometer"].map(text)), windowed, drifting];

const dynamics = await createDynamicsManager(module);
const options = { time: 0.37, seed: 7, offset: { position: [0.1, 0.2, 0.3] } };
const kinds = ["gps", "accelerometer", "gyroscope", "magnetometer"];
rows.filter(r => r[0] === 0).forEach((r, i) => {
    const d = dynamics.describe(dynamics.addSensorJson(files[i], options));
    const p = d.noise;
    const noise = p[0] === 1 ? [1, 0, ...p.slice(1, 7), 0, 0] : p[0] === 2 ? p : Array(10).fill(0);
    assert.deepEqual([0, i, kinds.indexOf(d.kind), d.rate, d.lag, d.collectionWindow, d.launches,
        ...d.reference, ...noise], r, `file ${i}`);
});
assert.deepEqual(rows.filter(r => r[0] === 1).map(r => r[2]), [1, 1, 1, 1, 0]);
assert.throws(() => dynamics.addSensorJson(files[1], { template: "GPS" }), RangeError);
assert.throws(() => dynamics.addSensorJson(files[0].replace('"ChNoiseNormal"', '"ChNoiseRandomWalks"')), RangeError);
assert.throws(() => dynamics.addSensorJson(files[0].replace('"GPS"', '"Camera"')), RangeError);
assert.throws(() => dynamics.addSensorJson(files[0].replace("ChFilterGPSAccess", "ChFilterGyroAccess")), RangeError);
assert.throws(() => dynamics.addSensorJson("{"), RangeError);
// A lag that no queue can hold is rejected, not wrapped to an empty queue.
assert.throws(() => dynamics.addSensorJson(files[0].replace('"Lag": 0.1', '"Lag": 1e30')), RangeError);
assert.equal(dynamics.describe(dynamics.addSensorJson(files[3], { template: "Magnetometer" })).kind, "magnetometer");
console.log(`${rows.length} rows matched`);
