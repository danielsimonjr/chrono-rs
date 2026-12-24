// Read the dynamic sensor JSON files through Wasm and compare the stored
// parameters exactly with the compiled ChSensorUtilsJSON, as sensor_json.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDynamicsManager, createSystem, readSensorJson } from "../web/chrono.mjs";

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

// The camera, lidar and radar files of rows 2 and 3, as sensor_json.rs.
const data = path => readFile(new URL(`../../data/sensor/json/${path}.json`, import.meta.url), "utf8");
const lidarModes = `{"Type": "Sensor", "Template": "Lidar",
 "Properties": {"Update Rate": 10, "Width": 20, "Height": 4, "Horizontal Field of View": 1.5,
  "Max Vertical Angle": 0.3, "Min Vertical Angle": -0.1, "Max Distance": 40.5, "Sample Radius": 3,
  "Vertical Divergence Angle": 0.002, "Horizontal Divergence Angle": 0.004, "Return Mode": "MEAN_RETURN",
  "Near Clip": 0.25, "Lag": 0.05, "Collection Window": 0.1},
 "Filters": [{"Filter": "ChFilterDIAccess"}, {"Filter": "ChFilterLidarIntensityClip", "Intensity Threshold": 0.1,
   "Default Distance": 0}, {"Filter": "ChFilterLidarReduce", "Reduce Radius": 2},
  {"Filter": "ChFilterLidarReduce", "Return Mode": "DUAL_RETURN", "Reduce Radius": 1, "Name": "Dual"},
  {"Filter": "ChFilterSavePtCloud", "Data Path": "out/"}, {"Filter": "ChFilterXYZIAccess"}]}`;
const optical = [
    [await data("generic/Camera"), false],
    [`{"Type": "Sensor", "Template": "Camera",
 "Properties": {"Update Rate": 12.5, "Width": 64, "Height": 48, "Horizontal Field of View": 2.1, "Lens Model": "FOV_LENS"}}`, true],
    [`{"Type": "Sensor", "Template": "Camera",
 "Properties": {"Update Rate": 7, "Width": 3, "Height": 2, "Horizontal Field of View": 0.7, "Supersample Factor": 3,
  "Lens Type": "", "Lens Model": "FOV_LENS", "Lag": 0.125, "Exposure Time": 0.01}}`, false],
    [await data("generic/Lidar"), false],
    [await data("Velodyne/HDL-32E"), false],
    [await data("Velodyne/VLP-16"), false],
    [lidarModes, false],
    [lidarModes.replace("MEAN_RETURN", "FIRST_RETURN"), false],
    [lidarModes.replace("MEAN_RETURN", "LAST_RETURN"), false],
    [lidarModes.replace("MEAN_RETURN", "DUAL_RETURN"), true],
    [`{"Type": "Sensor", "Template": "Radar",
 "Properties": {"Update Rate": 25, "Width": 30, "Height": 10, "Horizontal Field of View": 0.8,
  "Vertical Field of View": 0.15, "Max Distance": 120, "Near Clip": 0.5, "Lag": 0.3, "Collection Window": 0.02},
 "Filters": [{"Filter": "ChFilterRadarProcess"}, {"Filter": "ChFilterRadarXYZReturn", "Name": "xyz"},
  {"Filter": "ChFilterRadarSavePC", "Data Path": "radar/"}, {"Filter": "ChFilterRadarAccess"},
  {"Filter": "ChFilterRadarXYZAccess"}]}`, false],
];
const filterNames = ["ChFilterCameraNoiseConstNormal", "ChFilterCameraNoisePixDep", "ChFilterLidarNoiseXYZI",
    "ChFilterVisualize", "ChFilterSave", "ChFilterSavePtCloud", "ChFilterGrayscale", "ChFilterR8Access",
    "ChFilterRGBA8Access", "ChFilterXYZIAccess", "ChFilterDIAccess", "ChFilterAccelAccess", "ChFilterGyroAccess",
    "ChFilterMagnetAccess", "ChFilterGPSAccess", "ChFilterPCfromDepth", "ChFilterLidarIntensityClip",
    "ChFilterLidarReduce", "ChFilterRadarXYZReturn", "ChFilterRadarProcess", "ChFilterRadarSavePC",
    "ChFilterRadarAccess", "ChFilterRadarXYZAccess", "ChFilterVisualizePointCloud", "ChFilterImageResize"];
let differing = 0;
for (const [k, [file, differs]] of optical.entries()) {
    const r = rows.find(row => row[0] === 2 && row[1] === k);
    const s = await readSensorJson(module, file, { compiledQuirks: true });
    const inclusive = await readSensorJson(module, file);
    assert.equal(JSON.stringify(s) !== JSON.stringify(inclusive), differs, `file ${k}`);
    differing += differs;
    const head = [s.lag ?? -1, s.collectionWindow ?? -1, s.updateRate];
    const t = s.settings;
    if (s.template === "camera") {
        assert.deepEqual([0, ...head, t.width, t.height, t.fov, t.supersample, ["pinhole", "fov"].indexOf(t.lens)],
            r.slice(2), `file ${k}`);
    } else if (s.template === "lidar") {
        assert.deepEqual([1, ...head, t.width, t.height, t.fov, t.maxElevation, t.minElevation, t.far, 0, t.sampleRadius,
            t.verticalDivergence, t.horizontalDivergence, t.returnMode, t.near],
            r.slice(2), `file ${k}`);
    } else {
        assert.deepEqual([2, ...head, t.width, t.height, t.fov, t.verticalFov, t.far, t.near], r.slice(2), `file ${k}`);
    }
    const expected = rows.filter(row => row[0] === 3 && row[1] === k);
    assert.equal(s.filters.length, expected.length, `file ${k}`);
    s.filters.forEach((f, i) => assert.deepEqual([k, i, filterNames.indexOf(f.filter), ...f.arguments, +f.named],
        expected[i].slice(1), `file ${k} filter ${i}`));
}
assert.equal(differing, 2);
// The one turn of the lidar file is the f32 of the C++, 1.75e-7 rad above 2 pi, not 2 pi.
{
    const fov = (await readSensorJson(module, optical[3][0])).settings.fov;
    assert.equal(fov, 6.2831854820251465);
    assert.equal(fov, Math.fround(2 * Math.PI));
    assert.ok(fov - 2 * Math.PI > 1.7e-7);
    await assert.rejects(readSensorJson(module, optical[3][0].replace("6.28318530718", "6.2831858")), RangeError);
}
assert.equal((await readSensorJson(module, optical[1][0])).settings.lens, "fov");
// A file without a filter list whose text holds "Filters" as a value is
// read as natively; the export does not search the text for the key.
{
    const named = optical[1][0].replace('"Lens Model"', '"Name": "Filters", "Lens Model"');
    const read = await readSensorJson(module, named);
    assert.equal(read.settings.lens, "fov");
    assert.equal(read.filters.length, 0);
}
assert.equal((await readSensorJson(module, optical[9][0])).settings.returnMode, 4);
// `mode` names the same return mode as the beam option of scan, so a file drives a scan directly.
{
    const modes = { STRONGEST_RETURN: "strongest", MEAN_RETURN: "mean", FIRST_RETURN: "first", LAST_RETURN: "last",
        DUAL_RETURN: "dual" };
    for (const [key, name] of Object.entries(modes)) {
        const s = (await readSensorJson(module, lidarModes.replace("MEAN_RETURN", key))).settings;
        assert.equal(s.mode, name, key);
        assert.equal(s.returnMode, Object.keys(modes).indexOf(key));
    }
    const world = await createSystem(module);
    world.addBody({ mass: 1, position: [5, 0, 0], radius: 1 });
    const s = (await readSensorJson(module, lidarModes.replace("MEAN_RETURN", "DUAL_RETURN"))).settings;
    const frame = world.scan({ width: s.width, height: s.height, fov: s.fov, far: s.far,
        beam: { sampleRadius: s.sampleRadius, mode: s.mode } });
    assert.equal(frame.returnsPerBeam, 2);
}
// Rejections: another template for a typed reader, an unknown filter, a bad
// size, a lidar beyond the ray limit, and the text limit.
await assert.rejects(readSensorJson(module, optical[3][0], { template: "Camera" }), RangeError);
await assert.rejects(readSensorJson(module, optical[0][0].replace("ChFilterGrayscale", "ChFilterSobel")), RangeError);
await assert.rejects(readSensorJson(module, optical[0][0].replace('"Width": 1280', '"Width": 0')), RangeError);
// A ray count of 2^31 x 2^31 x 2 x 2 = 2^64 must not wrap to zero.
await assert.rejects(readSensorJson(module, optical[0][0].replace('"Width": 1280', '"Width": 2147483648')
    .replace('"Height": 720', '"Height": 2147483648')), RangeError);
await assert.rejects(readSensorJson(module, optical[3][0].replace('"Sample Radius": 2', '"Sample Radius": 3')), RangeError);
await assert.rejects(readSensorJson(module, optical[0][0], { compiledQuirks: 1 }), RangeError);
await assert.rejects(readSensorJson(module, " ".repeat((1 << 20) + 1)), RangeError);
{
    // The largest text: a camera file padded to 1 MiB, then one byte more;
    // the raw export rejects a quirks value above 1.
    const padded = optical[0][0].padEnd(1 << 20, " ");
    assert.equal((await readSensorJson(module, padded)).settings.width, 1280);
    await assert.rejects(readSensorJson(module, padded + " "), RangeError);
    const { exports: raw } = await WebAssembly.instantiate(module, {});
    const bytes = new TextEncoder().encode(padded);
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    assert.equal(raw.sensor_json_read(2), 0);
    assert.ok(raw.sensor_json_read(0) > 0);
    assert.ok(raw.memory.buffer.byteLength <= 96 << 20, `${raw.memory.buffer.byteLength >> 20} MiB`);
    // A list of 257 filters is refused, 256 are read.
    const list = n => optical[0][0].replace(/"Filters":\s*\[[^]*\]/, `"Filters": [${Array(n).fill('{"Filter": "ChFilterGrayscale"}').join(",")}]`);
    assert.equal((await readSensorJson(module, list(256))).filters.length, 256);
    await assert.rejects(readSensorJson(module, list(257)), RangeError);
    // 50,000 keys in one object (0.6 MiB): the duplicate check sorts the keys once, so the call is accepted, and one
    // repeated key, also the first one at the end, is still a rejected file.
    const keys = Array.from({ length: 50000 }, (_, i) => `"k${i}":${i}`).join(",");
    const many = optical[0][0].replace(/^\{/, `{"Junk": {${keys}},`);
    assert.ok(many.length > 600000 && many.length <= 1 << 20, `${many.length}`);
    assert.equal((await readSensorJson(module, many)).settings.width, 1280);
    await assert.rejects(readSensorJson(module, many.replace(`"k49999":49999}`, `"k49999":49999,"k0":0}`)), RangeError);
}
console.log(`${optical.length} optical sensor files`);
