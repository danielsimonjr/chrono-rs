// Usage: node rust/tests/phys_camera.mjs [path/to/chrono_rs.wasm]
// The filter chain of ChPhysCameraSensor through Wasm, against phys-camera.csv (see phys_camera.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters, createPhysCamera } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// The bounds of phys_camera.rs: the port rounds exp, atan, cos and log2 once from f64, so the values are the native ones.
// A vignetted pixel carries one step of the last place of the atanf and cosf of the reference.
const tolerance = 2.4e-7, vignetted = 4.1e-7;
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
let compared = 0, largest = 0;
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
    // Every pixel, also where the C++ blur reads the next row or past the buffer (read as zeros, see phys_camera.rs).
    developed.forEach((a, i) => {
        const e = develop[i];
        if (Number.isNaN(e)) return assert.ok(Number.isNaN(a), `case ${id} value ${i}: ${a} ${e}`);
        const error = Math.abs(a - e) / Math.max(Math.abs(e), 1);
        assert.ok(error <= (filters.vignetting ? vignetted : tolerance), `case ${id} value ${i}: ${a} ${e}`);
        largest = Math.max(largest, error);
    });
    assert.deepEqual([...captured], rgba16, `case ${id}`);
    compared++;
}
assert.equal(compared, 12);

// Defect d: a negative count of electrons has no shot noise; with compiledQuirks it is NaN as in the kernel.
for (const compiledQuirks of [false, true]) {
    const noisy = await createPhysCamera(source, { width: 1, height: 1, filters: { noise: true }, compiledQuirks });
    noisy.setModel({ readNoise: [0, 0, 0] });
    const out = noisy.develop(new Float32Array([-2, -2, 0.25, 1]), 5);
    for (const c of [0, 1])
        assert.equal(out[c], compiledQuirks ? NaN : Math.fround(-2 + Math.fround(0.512)), `${compiledQuirks} ${c}`);
    assert.ok(Number.isFinite(out[2]));
}

// The same through the single filter of createImageFilters.
{
    const filters = await createImageFilters(source);
    const frame = new Float32Array([-2, -2, 0.25, 1]);
    const plain = filters.electronNoise(frame, 1, 1, { readNoise: [0, 0, 0], seed: 5 });
    const quirky = filters.electronNoise(frame, 1, 1, { readNoise: [0, 0, 0], seed: 5, compiledQuirks: true });
    assert.equal(plain[0], Math.fround(-2 + Math.fround(0.512)));
    assert.ok(Number.isNaN(quirky[0]) && Number.isNaN(quirky[1]) && quirky[2] === plain[2]);
    assert.throws(() => filters.electronNoise(frame, 1, 1, { compiledQuirks: 1 }), RangeError);
}
// Defect e: the compiled blur at the right border adds the first pixel of the next row (see phys_camera.rs).
{
    const filters = await createImageFilters(source);
    const rgbd = new Float32Array(24).map((_, i) => (i % 4 === 3 ? 5 : i % 4 === 0 ? (i >> 2) + 1 : 0));
    const optics = { focalLength: 0.05, focusDistance: 2, fNumber: 1.8, pixelSize: 1.6e-4, gain: 1, bias: 0 };
    const documented = filters.defocus(rgbd, 2, 3, optics);
    const compiled = filters.defocus(rgbd, 2, 3, { ...optics, compiledQuirks: true });
    const g = k => Math.exp(-k * k / 0.5) / (Math.sqrt(2 * Math.PI) * 0.5);
    assert.ok(Math.abs(compiled[4] - documented[4] - (3 * g(1) * g(0) + 5 * g(1) * g(1))) < 1e-5);
    assert.equal(compiled[0], documented[0]);
}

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
console.log(`phys camera: ${compared} chains, largest error ${largest}, ${(large.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
