// Replay sensor-graph.csv through Wasm: ChFilter::Initialize of every filter on every sensor class and input buffer,
// with the same exact comparison as sensor_graph.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSensorManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-graph.csv", import.meta.url), "utf8");
const sm = await createSensorManager(module);
const classes = ["gps", "accelerometer", "gyroscope", "magnetometer", "tachometer", "camera", "physCamera", "depth",
    "normal", "segmentation", "lidar", "radar"];
const graphError = {
    "-1": "Invalid filter graph on sensor [S]. Filter [F] cannot be supplied a null input buffer.",
    "-2": "Invalid filter graph on sensor [S]. Filter [F] has incompatible input buffer type.",
    "-3": "Invalid filter graph on sensor [S]. Filter [F] was applied to incompatible sensor type.",
};
let rows = 0;
for (const line of csv.trim().split("\n")) {
    const [c, k, input, result, ...text] = line.split(",");
    const code = Number(k);
    const filter = code >= 100 ? { access: sm.buffers[code - 100] } : sm.filters[code];
    const call = () => sm.initializeFilter(classes[c], filter, input === "18" ? null : sm.buffers[input]);
    if (Number(result) >= 0) assert.equal(call(), sm.buffers[result], line);
    else {
        const message = result === "-4" ? text.join(",").replaceAll(";", ",").replaceAll("\\n", "\n") : graphError[result];
        assert.throws(call, e => e.message === message, line);
    }
    rows++;
}
assert.equal(rows, 11628);
// Bad arguments are refused before any work.
assert.throws(() => sm.initializeFilter("camera", "ChFilterGrayscale", "Pixel"), RangeError);
assert.throws(() => sm.initializeFilter("sonar", "ChFilterGrayscale", null), RangeError);
// The enum names of ChSensorUtils (sensor-names.csv).
const types = ["CameraLensModelType", "CameraNoiseModelType", "LightType", "LidarReturnMode", "LidarNoiseModelType"];
const names = (await readFile(new URL("sensor-names.csv", import.meta.url), "utf8")).trim().split("\n");
for (const line of names) {
    const [kind, ordinal, ...text] = line.split(",");
    assert.equal(sm.enumName(types[kind], Number(ordinal)), text.join(","), line);
}
assert.equal(names.length, 30);
// The default names of the filter constructors (sensor-defaults.csv).
const namesWithoutCuda = ["Grayscale", "ImageHalf4ToRGBA8", "RGBDHalf4ToImageHalf4", "RGBDHalf4ToR8", "ImageHalf4ToRGBA16",
    "DepthToRGBA8", "NormalToRGBA8", "ImageResize", "ImgAlias"];
const defaults = (await readFile(new URL("sensor-defaults.csv", import.meta.url), "utf8")).trimEnd().split("\n");
for (const line of defaults) {
    const at = line.indexOf(","), code = Number(line.slice(0, at));
    const given = sm.defaultName(code >= 100 ? { access: sm.buffers[code - 100] } : sm.filters[code]), name = line.slice(at + 1);
    // The image operations of the CUDA build have no name; the port has the names that the other builds give.
    if (code === 5 || (code >= 9 && code <= 16)) assert.deepEqual([name, given], ["", namesWithoutCuda[code === 5 ? 0 : code - 8]], line);
    else assert.equal(given, name, line);
}
assert.equal(defaults.length, 51);
assert.throws(() => sm.defaultName("ChFilterNone"), RangeError);
assert.throws(() => sm.enumName("Integrator", 0), RangeError);
console.log(`sensor_graph.mjs: ${rows} rows, ${names.length} names`);
