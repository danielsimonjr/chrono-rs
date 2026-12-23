// Usage: node rust/tests/phys_camera.mjs [path/to/chrono_rs.wasm]
// The filter chain of ChPhysCameraSensor through Wasm, against phys-camera.csv (see phys_camera.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPhysCamera } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// As in phys_camera.rs: the f32 formulas of the kernels except the closed-form vignetting and the f64 noise.
const tolerance = 2e-6;
const text = await readFile(new URL("./phys-camera.csv", import.meta.url), "utf8");
const number = v => v.endsWith("nan") ? NaN : Number(v);
let width, height, rgbd;
const cases = [];
for (const row of text.trim().split("\n").map(line => line.split(",").map(number))) {
    if (row[0] === 0) [width, height, rgbd] = [row[1], row[2], Float32Array.from(row.slice(3))];
    else if (row[0] === 1) cases.push({ id: row[1], head: row.slice(2) });
    else if (row[0] === 2) cases.at(-1).develop = row.slice(2);
    else if (row[0] === 3) cases.at(-1).rgba16 = row.slice(2);
    else cases.at(-1).threw = true;
}
assert.equal(cases.length, 13);
const bright = curve => ({
    control: { fNumber: 1.8, exposureTime: 0.02, iso: 0.8, focalLength: 0.05, focusDistance: 2 },
    model: { sensorWidth: 0.024, pixelSize: 4e-6, maxSceneLight: 1e3, efficiencies: [0.4, 0.55, 0.3], defocusGain: 1,
        defocusBias: 0.5, vignettingGain: 0.8, aggregatorGain: 5e5, ...curve, responseGains: [0.002, 0.0025, 0.0015],
        responseBiases: [0.01, -0.02, 0], darkCurrents: [5, 6, 7], noiseGains: [0.1, 0.2, 0.3], readNoise: [0.5, 1, 1.5],
        fpnSeed: 4321 },
});
const setups = { 4: bright({ curve: "linear" }), 5: bright({ curve: "gamma", gamma: 1.4 }), 6: bright({ curve: "sigmoid" }) };
for (const id of [7, 8, 10, 12]) setups[id] = setups[4];
setups[9] = setups[6];
const names = ["defocus", "vignetting", "aggregator", "noise", "response"];
let compared = 0, flips = 0;
for (const { id, head, develop, rgba16, threw } of cases) {
    const filters = Object.fromEntries(names.map((name, i) => [name, head[i] !== 0]));
    const camera = await createPhysCamera(source, { width, height, filters, motionBlur: filters.defocus, updateRate: 30,
        compiledQuirks: true });
    if (id === 11) {
        // The C++ takes the curve 3 and throws when it renders; the model setter refuses it.
        assert.ok(threw);
        const before = camera.state();
        assert.throws(() => camera.setModel({ curve: "cubic" }), RangeError);
        assert.deepEqual(camera.state(), before);
        continue;
    }
    if (setups[id]) {
        camera.setControl(setups[id].control);
        camera.setModel(setups[id].model);
    }
    if (id === 12) camera.setControl({ fNumber: 2.8, exposureTime: 0.01, iso: 1.6, focalLength: 0.035, focusDistance: 0.9 });
    const state = camera.state();
    assert.deepEqual([state.fov, state.collectionWindow, state.lag, state.filterCount, state.noiseSeed,
        ...state.filterParameters], head.slice(5), `case ${id}`);
    const seed = filters.noise ? state.noiseSeed : 1234;
    const developed = camera.develop(rgbd, seed);
    const captured = camera.capture(rgbd, seed);
    // The pixels whose blur reaches past the border, where the C++ kernel reads the next row.
    const [f, U, N, C, gain, bias] = state.filterParameters;
    const border = i => {
        if (!filters.defocus) return false;
        const d = rgbd[4 * i + 3];
        if (d <= 1e-9) return false;
        const circle = Math.ceil(Math.fround(f * f * Math.abs(d - U) / (N * C * d * (U - f))));
        if (circle <= 1) return false;
        const size = Math.max(1, Math.trunc(gain * circle + bias)) | 1;
        return size > 1 && (i % width + (size >> 1) >= width || Math.floor(i / width) + (size >> 1) >= height);
    };
    let differ = 0;
    developed.forEach((a, i) => {
        const e = develop[i];
        const same = Number.isNaN(e) ? Number.isNaN(a) : Math.abs(a - e) <= tolerance * Math.max(Math.abs(e), 1);
        if (border(i >> 2)) differ += Number(!same);
        else assert.ok(same, `case ${id} value ${i}: ${a} ${e}`);
    });
    if (id === 1) assert.ok(differ > 0);
    captured.forEach((a, i) => {
        if (border(i >> 2) || a === rgba16[i]) return;
        const scaled = Math.min(Math.max(develop[i], 0), 1) * 65535;
        assert.ok(Math.abs(scaled - Math.round(scaled)) <= tolerance * 65535 && Math.abs(a - rgba16[i]) === 1,
            `case ${id} value ${i}: ${a} ${rgba16[i]}`);
        flips++;
    });
    compared++;
}
assert.equal(compared, 12);
assert.ok(flips <= 4, `${flips} values on a step`);

// Rejections leave the sensor as it was.
const camera = await createPhysCamera(source, { width: 4, height: 3, filters: { noise: true, defocus: true } });
const before = camera.state();
assert.equal(before.noiseSeed, 1234);
for (const control of [{ fNumber: 0 }, { exposureTime: -1 }, { iso: -1 }, { focalLength: 0 }, { focusDistance: 0.01 },
    { iso: NaN }]) {
    assert.throws(() => camera.setControl(control), RangeError, JSON.stringify(control));
    assert.deepEqual(camera.state(), before);
}
for (const model of [{ sensorWidth: 0 }, { pixelSize: -1 }, { maxSceneLight: -1 }, { efficiencies: [1, -1, 1] },
    { readNoise: [0, 0, -1] }, { curve: "log" }, { fpnSeed: -1 }, { fpnSeed: 2 ** 32 }, { responseGains: [1, 1] }]) {
    assert.throws(() => camera.setModel(model), RangeError, JSON.stringify(model));
    assert.deepEqual(camera.state(), before);
}
camera.setModel({ fpnSeed: 99 });
assert.equal(camera.state().noiseSeed, 99);
for (const frame of [new Float32Array(47), [0, 0, 0, 0], new Float32Array(49)])
    assert.throws(() => camera.develop(frame, 1), RangeError);
assert.throws(() => camera.capture(new Float32Array(48), -1), RangeError);
for (const options of [{ width: 0, height: 1 }, { width: 2048, height: 1025 }, { width: 2, height: 2, lens: "fish" },
    { width: 2, height: 2, updateRate: 0 }, { width: 2, height: 2, filters: { blur: true } },
    { width: 2, height: 2, extra: 1 }])
    await assert.rejects(createPhysCamera(source, options), RangeError, JSON.stringify(options));

// The largest frame, 2^21 pixels through every filter, keeps the memory below 96 MiB.
const large = await createPhysCamera(source, { width: 2048, height: 1024, filters: Object.fromEntries(names.map(n => [n, true])) });
// Every pixel at the focus distance of 3 m keeps the blur to one tap; the buffers of the blur are allocated all the same.
const frame = new Float32Array(4 * 2048 * 1024).map((_, i) => (i % 4 === 3 ? 3 : (i % 11) / 11));
assert.equal(large.capture(frame, 5).length, frame.length);
assert.equal(large.develop(frame, 5).length, frame.length);
assert.ok(large.memoryBytes() < 96 * 2 ** 20, `${large.memoryBytes()} bytes`);
console.log(`phys camera: ${compared} chains, ${flips} values on a step, ${(large.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
