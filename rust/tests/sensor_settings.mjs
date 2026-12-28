// Replay sensor-settings.csv through Wasm: the getters of the ray-traced sensors after their constructors and setters,
// with the comparisons of sensor_settings.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSensorManager } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("sensor-settings.csv", import.meta.url), "utf8");
const sm = await createSensorManager(module);
const lenses = ["pinhole", "fov", "radial"];
const integrators = ["path", "volumetric", "transient", "timeGated", "miTransient", "legacy"];
const shapes = ["rectangular", "elliptical"];
const modes = ["strongest", "mean", "first", "last", "dual"];
const curves = ["gamma", "sigmoid", "linear"];
const k = [0.08, -0.02, 0.004];
const body = { position: [0, 0, 0], rotation: [1, 0, 0, 0], velocity: [1.5, -2.25, 0.125], angularVelocity: [0.5, -0.75, 2],
    acceleration: [0, 0, 0], angularAcceleration: [0, 0, 0] };
const full = { factor: 3, indirect: true, denoiser: true, integrator: "path", gamma: 1.5, fog: true };
const plain = (kind, options = {}) => [
    { kind, rate: 30, width: 64, height: 48, fov: 1.408 },
    { kind, rate: 5, width: 40, height: 30, fov: 0.9, ...options }];
const all = { defocus: true, vignetting: true, aggregator: true, noise: true, response: true };
const single = Object.keys(all).map(name => ({ kind: "physCamera", rate: 10, width: 8, height: 6, lens: "fov",
    filters: { [name]: true } }));
const cases = {
    5: { 0: plain("camera")[0], 1: { kind: "camera", rate: 12.5, width: 80, height: 45, fov: 0.9, lens: "fov", ...full },
        9: { kind: "camera", rate: 10, width: 4, height: 3, fov: 1 } },
    6: [{ kind: "physCamera", rate: 20, width: 64, height: 48 },
        { kind: "physCamera", rate: 4, width: 80, height: 45, lens: "radial", filters: all, motionBlur: true, ...full,
            factor: 2, gamma: 1.25 }, ...single],
    7: plain("depth", { lens: "radial", maxDepth: 25 }),
    8: plain("normal", { lens: "fov", radial: k }),
    9: plain("segmentation", { lens: "radial", radial: k }),
    10: [{ kind: "lidar", rate: 5, width: 90, height: 30, fov: 2 * Math.PI, maxAngle: 0.2618, minAngle: -0.2618, maxDistance: 100 },
        ...modes.map((mode, i) => ({ kind: "lidar", rate: 10, width: 8 + i, height: 4, fov: 1.5, maxAngle: 0.3, minAngle: -0.1,
            maxDistance: 40, shape: shapes[i % 2], sampleRadius: 1 + i, vertical: 0.002, horizontal: 0.004, mode, near: 0.05 }))],
    11: [{ kind: "radar", rate: 5, width: 100, height: 50, fov: 2, verticalFov: 0.5, maxDistance: 100 },
        { kind: "radar", rate: 7, width: 16, height: 9, fov: 1.25, verticalFov: 0.4, maxDistance: 60, near: 0.25 }],
    12: [plain("camera")[0], { kind: "camera", rate: 12.5, width: 80, height: 45, fov: 0.9, factor: 3, gamma: 1.5 }],
};
const steps = {
    5: [s => s.setRadial(k), s => s.setLens("radial"), s => s.setGamma(2.4), s => s.setSampleFactor(2), s => s.setFog(false),
        s => s.setLens("pinhole")],
    6: [s => s.setRadial(k),
        s => s.setControl({ fNumber: 2.8, exposureTime: 0.01, iso: 400, focalLength: 0.02, focusDistance: 5 }),
        s => s.setModel({ sensorWidth: 0.02, pixelSize: 4e-6, maxSceneLight: 300, efficiencies: [0.5, 0.6, 0.7], defocusGain: 3,
            defocusBias: 0.5, vignettingGain: 1.5, aggregatorGain: 2e7, curve: "gamma", gamma: 0.8, responseGains: [1, 1.5, 2],
            responseBiases: [0.1, 0.2, 0.3], darkCurrents: [1, 2, 3], noiseGains: [0.1, 0.2, 0.3], readNoise: [0.5, 0.6, 0.7],
            fpnSeed: 99 }),
        s => s.setControl({ fNumber: 1.4, exposureTime: 1, iso: 100, focalLength: 0.03, focusDistance: 2 })],
    7: [s => s.setRadial(k), s => s.setMaxDepth(12.5)],
    12: [s => s.setFov(1.2), s => s.setGamma(2.4), s => s.setSampleFactor(2)],
};
const lens = s => [s.fov, lenses.indexOf(s.lens), ...s.lensParameters];
const rendering = s => [...s.radial, +s.denoiser, +s.indirect, integrators.indexOf(s.integrator), s.gamma, s.factor, +s.fog];
const read = {
    camera: s => [...lens(s), ...rendering(s)],
    physCamera({ control: c, model: m, ...s }) {
        return [...lens(s), ...rendering(s), c.fNumber, c.exposureTime, c.iso, c.focalLength, c.focusDistance, m.sensorWidth,
            m.pixelSize, m.maxSceneLight, m.defocusGain, m.defocusBias, m.vignettingGain, m.aggregatorGain,
            ...m.responseGains, ...m.responseBiases, m.gamma, curves.indexOf(m.curve), ...m.darkCurrents, ...m.noiseGains,
            ...m.readNoise, m.fpnSeed];
    },
    depth: s => [...lens(s), s.maxDepth],
    normal: lens,
    segmentation: lens,
    lidar: s => [s.fov, s.maxAngle, s.minAngle, s.maxDistance, s.near, shapes.indexOf(s.shape), s.sampleRadius, s.horizontal,
        s.vertical, modes.indexOf(s.mode), +s.dual],
    radar(s, sensor) {
        const { translational, angular } = sensor.parentVelocities([body]);
        return [s.fov, s.verticalFov, s.maxDistance, s.near, ...translational, ...angular];
    },
};
let sensor, rows = 0;
for (const line of csv.trim().split("\n")) {
    const f = line.split(",");
    const [c, n, step] = f.slice(0, 3).map(Number);
    let expected = f.slice(9).map(Number);
    if (step === 0) sensor = sm.raySensor(cases[c][n]);
    if (c === 5 && n === 9) assert.equal(sensor.setRadial(expected.slice(11, 14)), true, line);
    else if (step > 0) assert.equal(steps[c][step - 1](sensor), true, line);
    const s = sensor.settings(), d = sensor.describe();
    assert.deepEqual([...s.launchSize, d.rate, d.lag, d.collectionWindow], f.slice(3, 8).map(Number), line);
    rows++;
    if (c === 12) {
        // ChVulkanCameraSensor has no filter: its render filter converts the image.
        assert.deepEqual([s.fov, s.gamma, s.factor], expected, line);
        assert.equal(f[8], "");
        continue;
    }
    const filters = d.filters.map(({ filter }) => filter.access ?? filter);
    assert.deepEqual(filters, f[8] ? f[8].split(";").map(v => v.split(":")[0]) : [], line);
    // The intrinsic matrix is replayed by camera_intrinsics.mjs.
    if (c <= 6) expected.splice(20, 9);
    const actual = read[s.kind](s, sensor);
    if (c === 6) assert.ok(Math.abs(actual[0] - expected[0]) <= 2 ** -22 * expected[0], line);
    if (c === 6) actual[0] = expected[0];
    assert.deepEqual(actual, expected, line);
}
assert.equal(rows, 100);

// The body, the rate and the offset pose of each class.
for (const c of [5, 6, 7, 8, 9, 10, 11]) {
    const sensor = sm.raySensor({ ...cases[c][c === 6 ? 0 : 1], parent: 7, rate: 25 });
    const pose = { position: [1, -2, 0.5], rotation: [0.6, 0, 0, 0.8] };
    assert.ok(sensor.setOffsetPose(pose));
    const { parent, rate, offset } = sensor.describe();
    assert.deepEqual({ parent, rate, offset }, { parent: 7, rate: 25, offset: pose });
}
// A physics-based camera keeps the radial coefficients of its options for every lens, as setRadial does.
for (const lens of ["pinhole", "fov", "radial"]) {
    const radial = [0.08, -0.02, 0.004];
    const sensor = sm.raySensor({ kind: "physCamera", rate: 10, width: 8, height: 6, lens, radial });
    assert.deepEqual(sensor.settings().radial, radial.map(Math.fround), lens);
    assert.equal(sensor.settings().lens, lens);
}
// The largest image and lidar, and one row above.
for (const [height, valid] of [[1024, true], [1025, false]]) {
    for (const c of [5, 10]) {
        const make = () => sm.raySensor({ ...cases[c][0], width: 2048, height, ...(c === 10 ? { sampleRadius: 1 } : { factor: 1 }) });
        if (valid) make(); else assert.throws(make, RangeError);
    }
}

// Refused options and setters leave the sensor as it is.
const camera = sm.raySensor(cases[5][1]);
const before = camera.settings();
for (const refused of [s => s.setFov(0), s => s.setGamma(0), s => s.setSampleFactor(0), s => s.setSampleFactor(1.5), s => s.setSampleFactor(2 ** 32),
    s => s.setRadial([1e30, 0, 0]), s => s.setMaxDepth(3), s => s.setControl(), s => s.setModel()]) {
    assert.equal(refused(camera), false);
}
assert.throws(() => camera.setGamma(NaN), RangeError);
assert.throws(() => camera.setLens("fisheye"), RangeError);
assert.throws(() => camera.setFog(1), RangeError);
assert.throws(() => camera.parentVelocities([]), RangeError);
assert.throws(() => camera.parentVelocities([{ ...body, velocity: [NaN, 0, 0] }]), RangeError);
assert.throws(() => camera.parentVelocities(new Array(32769).fill(body)), RangeError);
assert.deepEqual(camera.parentVelocities(new Array(32768).fill(body)),
    { translational: body.velocity, angular: body.angularVelocity });
assert.deepEqual(camera.settings(), before);
const base = cases[10][0];
for (const bad of [{ width: 0 }, { width: 1.5 }, { width: 2 ** 21 }, { sampleRadius: 0 }, { sampleRadius: 2 ** 32 }, { mode: "best" },
    { minAngle: 1 }, { maxDistance: undefined }, { rate: 0 }, { gamma: 2 }, { kind: "gps" }, { near: 200 }]) {
    assert.throws(() => sm.raySensor({ ...base, ...bad }), RangeError, JSON.stringify(bad));
}
// The setters work on a sensor of a manager; its sensor count does not change.
const m = sm.manager();
for (const c of [5, 6, 7, 8, 9, 10, 11]) {
    const index = m.addSensor(sm.raySensor(cases[c][c === 6 ? 0 : 1]));
    assert.equal(m.raySensor(index).setRadial([0.01, 0, 0]), c < 10);
    if (c < 10) assert.equal(m.raySensor(index).settings().radial[0], Math.fround(0.01));
}
assert.equal(m.raySensor(7).settings(), null);
// A JavaScript index above u32::MAX must never alias sensor zero.
const original = m.raySensor(0).settings();
for (const index of [2 ** 32, -1, 0.5, NaN]) {
    assert.throws(() => m.raySensor(index).setGamma(1.1), RangeError);
    assert.throws(() => sm.raySensor({ ...cases[5][0], parent: index }), RangeError);
    assert.throws(() => sm.rendered({ kind: "camera", rate: 10, parent: index }), RangeError);
    assert.throws(() => sm.dynamic({ kind: "gps", rate: 10, parent: index }), RangeError);
    assert.deepEqual(m.raySensor(0).settings(), original);
}
// A sensor of `rendered` has no settings.
assert.equal(sm.rendered({ kind: "camera", rate: 10 }).settings(), null);
m.dispose();

// Exercise the low-level descriptor and settings API before a sensor joins a manager.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const put = values => {
        const offset = w.mesh_values(values.length) >>> 0;
        assert.ok(offset);
        new Float64Array(w.memory.buffer, offset, values.length).set(values);
    };
    const get = n => {
        assert.ok(n > 0);
        return Array.from(new Float64Array(w.memory.buffer, w.output_buffer() >>> 0, n));
    };
    const descriptor = [2 ** 21, 1, 1, 0, 0, 0, 0, 0, 0, 5, 2.2, 1, 0];
    for (const bad of [descriptor.slice(1), [2 ** 21 + 1, ...descriptor.slice(1)], [...descriptor, 0]]) {
        put(bad);
        assert.equal(w.sensor_new_ray(5, 0, 10, 0), -1);
    }
    put(descriptor);
    assert.equal(w.sensor_new_ray(5, 0, NaN, 0), -1);
    assert.equal(w.sensor_new_ray(5, 0, 10, 0), 0);
    assert.equal(w.sensor_settings(-1, 1), -1);
    put([1.5]);
    assert.equal(w.sensor_change(-1, 0, 2), 1);
    const current = get(w.sensor_settings(-1, 0));
    assert.deepEqual(current.slice(0, 3), [5, 2 ** 21, 1]);
    assert.equal(current.at(-3), 1.5);
    for (const bad of [[NaN], [0], [1, 2]]) {
        put(bad);
        assert.equal(w.sensor_change(-1, 0, 2), 0);
        assert.deepEqual(get(w.sensor_settings(-1, 0)), current);
    }
    const row = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity,
        ...body.acceleration, ...body.angularAcceleration];
    put(row.slice(1));
    assert.equal(w.sensor_parent_velocities(-1, 0), -1);
    put(row);
    assert.equal(w.sensor_parent_velocities(-1, 1), -1);
    assert.deepEqual(get(w.sensor_parent_velocities(-1, 0)), [...body.velocity, ...body.angularVelocity]);
    put(new Float64Array(19 * 32769));
    assert.equal(w.sensor_parent_velocities(-1, 0), -1);
    const bodies = new Float64Array(19 * 32768);
    bodies.set(row);
    put(bodies);
    assert.deepEqual(get(w.sensor_parent_velocities(-1, 0)), [...body.velocity, ...body.angularVelocity]);
    put(descriptor);
    for (let i = 1; i < 4096; ++i) assert.equal(w.sensor_new_ray(5, 0, 10, 0), i);
    assert.equal(w.sensor_new_ray(5, 0, 10, 0), -1);
    assert.equal(w.sensor_settings(-1, 4096), -1);
    assert.deepEqual(get(w.sensor_settings(-1, 0)), current);
    // A nonfinite parent velocity must not reach the public buffer.
    row[7] = NaN;
    put(row);
    assert.equal(w.sensor_parent_velocities(-1, 0), -1);
}
{
    const pool = await createSensorManager(module);
    for (let i = 0; i < 4096; ++i) assert.equal(pool.raySensor(cases[5][0]).id, i);
    assert.throws(() => pool.raySensor(cases[5][0]), RangeError);
}
console.log(`sensor_settings.mjs: ${rows} rows`);
