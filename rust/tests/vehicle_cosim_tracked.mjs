// ChVehicleCosimTrackedVehicleNode through Wasm (replayTrackedVehicle) against the compiled
// run of src/tests/rust/vehicle-cosim-tracked.sh, with the tolerance of
// vehicle_cosim_tracked.rs, then the limits and rejections of the export.
// Usage: node rust/tests/vehicle_cosim_tracked.mjs WASM
import assert from "node:assert/strict";
import { readFileSync, readdirSync } from "node:fs";
import { replayTrackedVehicle } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const trace = readFileSync(new URL("vehicle-cosim-tracked.csv", import.meta.url), "utf8");
// Declared before comparing; see vehicle_cosim_tracked.rs.
const POSE = 1e-12;
const MIB = 1 << 20;
const root = new URL("../../data/vehicle/", import.meta.url);
// Every JSON file of the M113, by its name relative to the vehicle data directory.
const files = {};
for (const name of readdirSync(new URL("M113/", root), { recursive: true })) {
    if (name.endsWith(".json")) files[`M113/${name}`] = readFileSync(new URL(`M113/${name}`, root), "utf8");
}
const vehicle = files["M113/vehicle/M113_Vehicle_SinglePin.json"];
const options = { location: [-5, 0, 0.5], stepSize: 1e-3, steps: 3 };

// Initialization and step 0, then the refused step.
const run = await replayTrackedVehicle(wasm, trace, vehicle, files, options);
assert.deepEqual(run.calls, [18, 18]);
assert.equal(run.stopped, true);
const errors = Object.values(run.error);
assert.ok(errors.every(e => e >= 0 && e <= POSE), JSON.stringify(run.error));
assert.deepEqual(run.shoes, [63, 64]);
assert.equal(run.shoeMass, 18.02);
assert.equal(run.addendumRadius, 0.2605);

// The replay can fail: a vehicle 1 mm off.
const off = await replayTrackedVehicle(wasm, trace, vehicle, files, { ...options, location: [-5.001, 0, 0.5] });
assert.ok(off.error.other > 9e-4);
// A yaw turns the shoes.
const turned = await replayTrackedVehicle(wasm, trace, vehicle, files, { ...options, yaw: 1e-3 });
assert.ok(turned.error.other > 1e-6);
// Initialization alone, without a step to refuse.
const init = await replayTrackedVehicle(wasm, trace, vehicle, files, { ...options, steps: 0 });
assert.equal(init.stopped, false);
assert.ok(init.calls[0] < 18 && Object.values(init.error).every(e => e >= 0 && e <= POSE));

// Rejections.
const refused = async (...args) => assert.rejects(replayTrackedVehicle(wasm, ...args));
await refused(trace, vehicle, {}, options);
await refused("M,0,0", vehicle, files, options);
await refused(trace, files["M113/vehicle/M113_Vehicle_BandBushing.json"], files, options);
await refused(trace, vehicle, files, { ...options, stepSize: 0 });
await refused(trace, vehicle, files, { ...options, location: [NaN, 0, 0] });
await refused(trace, vehicle, { ...files, "a\0b": "x" }, options);
// A NUL inside a text would split it into further names and texts.
await refused(trace, vehicle, { ...files, pad: "x\0y\0z" }, options);

// The largest accepted input (8 MiB, padded with an unused file) within 96 MiB; one byte
// more is refused before parsing.
const size = f => [trace, vehicle, ...Object.entries(f).flat()].join("\0").length;
const base = size({ ...files, pad: "x" });
const padded = { ...files, pad: "x".repeat(8 * MIB - base + 1) };
assert.equal(size(padded), 8 * MIB);
const top = await replayTrackedVehicle(wasm, trace, vehicle, padded, options);
assert.deepEqual(top.calls, [18, 18]);
assert.ok(top.memoryBytes < 96 * MIB, `${top.memoryBytes} bytes`);
await refused(trace, vehicle, { ...padded, pad: padded.pad + "x" }, options);
console.log(`vehicle_cosim_tracked.mjs: initialization and step 0 within ${Math.max(...errors).toExponential(2)}; ${(top.memoryBytes / MIB).toFixed(0)} MiB at the largest input`);
