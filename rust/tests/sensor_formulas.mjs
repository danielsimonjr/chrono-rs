// Usage: node rust/tests/sensor_formulas.mjs [path/to/chrono_rs.wasm]
// Both branches of the filters in the Wasm module, against sensor-formulas.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters, createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const image = await createImageFilters(source);
const text = await readFile(new URL("./sensor-formulas.csv", import.meta.url), "utf8");
const names = ["cuda", "cpu"];
let input, seed, compared = 0, physical, filtered = 0;
for (const [kind, ...row] of text.trim().split("\n").map(line => line.split(",").map(Number))) {
    if (kind === 4) {
        seed = row[0];
        input = Uint8Array.from(row.slice(1));
    } else if (kind === 5) {
        const [formulas, model, a, b, ...expected] = row;
        const filter = model === 0 ? image.gaussianNoise : image.pixelNoise;
        const options = { formulas: names[formulas] };
        assert.deepEqual([...filter(input, a, b, seed, options)], expected);
        if (formulas === 0) assert.deepEqual([...filter(input, a, b, seed)], expected);
        const byName = model === 0 ? ["constNormal", { mean: a, stdev: b }] : ["pixelDependent", { slope: a, intercept: b }];
        assert.deepEqual([...image.cameraNoise(input, byName[0], { ...byName[1], seed, ...options })], expected);
        assert.deepEqual(image.cameraNoise(input, "none", { seed, ...options }), input);
        assert.throws(() => image.cameraNoise(input, "NONE"), RangeError);
        compared++;
    } else if (kind === 6) {
        assert.deepEqual([...image.grayscale(input, { formulas: names[row[0]] })], row.slice(1));
        if (row[0] === 0) assert.deepEqual([...image.grayscale(input)], row.slice(1));
        compared++;
    }
}
for (const [kind, ...row] of text.trim().split("\n").map(line => line.split(",").map(Number))) {
    if (kind === 7) physical = { seed: row[0], width: row[1], height: row[2], data: Float32Array.from(row.slice(3)) };
    // The defocus differs at the border, where the kernel reads the next row.
    if (kind !== 8 || row[0] === 0) continue;
    const { data, width, height } = physical, [filter, ...v] = row, three = i => v.slice(i, i + 3);
    const response = curve => image.response(data, width, height, { curve, iso: v[0], gains: three(1), biases: three(4), gamma: v[7] });
    const result = [
        () => image.vignette(data, width, height, { focalLength: v[0], sensorWidth: v[1], gain: v[2] }),
        () => image.expose(data, width, height, { fNumber: v[0], time: v[1], pixelSize: v[2], light: v[3], efficiencies: three(4), gain: v[7] }),
        () => image.electronNoise(data, width, height, { time: v[0], darkCurrents: three(1), gains: three(4), readNoise: three(7), seed: physical.seed }),
        () => response("gamma"), () => response("sigmoid"), () => response("linear"),
    ][filter - 1]();
    const expected = v.slice(10);
    assert.equal(result.length, expected.length);
    // Two f32 ulps, as in sensor_formulas.rs: the largest difference is 1.5 ulps.
    const ulp = 2 ** -23;
    result.forEach((x, i) => !Number.isFinite(expected[i]) ||
        assert.ok(Math.abs(x - expected[i]) <= 2 * ulp * Math.max(Math.abs(expected[i]), 1), `filter ${filter} value ${i}: ${x} ${expected[i]}`));
    filtered++;
}
assert.equal(filtered, 6);
{
    // One bright pixel out of focus spreads over its neighbors.
    const point = new Float32Array(4 * 81).map((_, i) => i % 4 === 3 ? 0.5 : 0);
    point.fill(1, 160, 163);
    const lens = { focalLength: 0.05, focusDistance: 2, fNumber: 1.8, pixelSize: 1e-4 };
    const blurred = image.defocus(point, 9, 9, lens);
    assert.ok(blurred[160] < 0.2 && blurred[164] > 0 && blurred[160 + 36] > 0);
    assert.throws(() => image.defocus(point, 9, 8, lens), RangeError);
    assert.throws(() => image.defocus(point, 9, 9, { ...lens, focusDistance: 0.01 }), RangeError);
    assert.throws(() => image.response(point, 9, 9, { curve: "log" }), RangeError);
    assert.throws(() => image.defocus(point, 9, 9, { compiledQuirks: 1 }), RangeError);
}
{
    // The defaults of the ChPhysCameraSensor constructor (ChPhysCameraSensor.cpp:68-115).
    const rgbd = Float32Array.from({ length: 4 * 12 }, (_, i) => i % 4 === 3 ? 0.4 + i / 20 : 0.01 * (i + 1));
    const same = (a, b) => assert.deepEqual([...a], [...b]);
    const lens = { focalLength: 0.012, focusDistance: 3, fNumber: 1.6, pixelSize: 5.86e-6 };
    same(image.defocus(rgbd, 4, 3), image.defocus(rgbd, 4, 3, { ...lens, gain: 4, bias: 0 }));
    same(image.vignette(rgbd, 4, 3), image.vignette(rgbd, 4, 3, { focalLength: 0.012, sensorWidth: 0.013, gain: 2 }));
    same(image.expose(rgbd, 4, 3), image.expose(rgbd, 4, 3,
        { fNumber: 1.6, time: 0.512, pixelSize: 5.86e-6, light: 250, efficiencies: [1, 1, 1], gain: 1e7 }));
    same(image.electronNoise(rgbd, 4, 3), image.electronNoise(rgbd, 4, 3,
        { time: 0.512, darkCurrents: [1, 1, 1], gains: [0.1, 0.1, 0.1], readNoise: [0, 0, 0], seed: 1234 }));
    const linear = image.response(rgbd, 4, 3);
    same(linear, image.response(rgbd, 4, 3, { curve: "linear", iso: 100, gains: [1, 1, 1], biases: [0, 0, 0] }));
    assert.ok(Math.abs(linear[0] - 100 * rgbd[0]) < 1e-5);
    // The sigmoid sets the fourth channel to 1.
    assert.equal(image.response(rgbd, 4, 3, { curve: "sigmoid" })[3], 1);
    // A gain that shrinks the blur of a pixel 1 m away to one pixel: a copy, or the one tap of CUDA.
    const near = Float32Array.of(0.25, 0.5, 1, 1);
    same(image.defocus(near, 1, 1, { gain: 0.01 }), near);
    const tap = image.defocus(near, 1, 1, { gain: 0.01, compiledQuirks: true });
    for (let c = 0; c < 3; c++) assert.ok(Math.abs(tap[c] - 36 / (2 * Math.PI) * near[c]) < 1e-5);
}
assert.equal(compared, 8);
assert.throws(() => image.grayscale(input, { formulas: "metal" }), RangeError);

// A sphere of 1 m at 5 m, and beams that miss it.
const world = await createSystem(source);
world.addBody({ fixed: true, position: [5, 0, 0], radius: 1 });
const scan = (mode, formulas) => world.scan({
    width: 9, height: 1, fov: Math.PI, near: 0.1, far: 50,
    beam: { sampleRadius: 2, mode, ...(formulas ? { formulas } : {}) },
});
const ranges = frame => Array.from({ length: frame.data.length / 6 }, (_, i) => frame.data[6 * i]);
for (const mode of ["mean", "first", "last", "strongest", "dual"]) {
    const cpu = ranges(scan(mode)), cuda = ranges(scan(mode, "cuda"));
    assert.deepEqual(ranges(scan(mode, "cpu")), cpu);
    assert.ok(cpu.some(r => r === 0) && cpu.some(r => r > 3 && r < 6));
    const far = i => mode === "first" || (mode === "dual" && i % 2 === 1);
    // CUDA has no kernel for the last return.
    const base = mode === "last" ? ranges(scan("mean")) : cpu;
    assert.deepEqual(cuda, base.map((r, i) => r === 0 && far(i) ? 1e10 : r));
}
assert.throws(() => scan("mean", "metal"), RangeError);

// CUDA lets a negative range mirror a point, the CPU code limits the range.
const cloud = formulas => scan("mean").pointCloud({ noise: { range: 30 }, seed: 5, ...(formulas ? { formulas } : {}) });
assert.deepEqual(cloud().data, cloud("cpu").data);
const behind = frame => Array.from({ length: frame.count }, (_, i) => frame.point(i).position[0]).filter(x => x < 0).length;
assert.equal(behind(cloud("cpu")), 0);
let mirrored = 0;
for (let seed = 1; seed < 9; seed++) {
    mirrored += behind(scan("mean").pointCloud({ noise: { range: 30 }, seed, formulas: "cuda" }));
}
assert.ok(mirrored > 0);
assert.throws(() => cloud("metal"), RangeError);
// ChFilterCameraExposureCorrect: bytes of the kernels, exactly. A red channel at 0 and 255 only has no
// mean: it stays, or it becomes 255 with the compiled quirks.
let corrected = 0, pending;
for (const [kind, ...row] of text.trim().split("\n").map(line => line.split(",").map(Number))) {
    if (kind === 9) {
        const [a0, a1, a2, b0, b1, b2, time] = row;
        pending = { options: { a0, a1, a2, b0, b1, b2, time }, rgba: Uint8Array.from(row.slice(9)) };
    }
    if (kind !== 10) continue;
    const { options, rgba } = pending;
    assert.deepEqual([...image.exposureCorrect(rgba, { ...options, compiledQuirks: true })], row);
    const saturated = rgba.every((v, i) => i % 4 || v === 0 || v === 255);
    image.exposureCorrect(rgba, options).forEach((v, i) =>
        assert.equal(v, saturated && i % 4 === 0 ? rgba[i] : row[i], `${i}`));
    // The R8 path: the red bytes alone as a gray image give the red bytes of the kernels.
    const red = bytes => Uint8Array.from(bytes.filter((_, i) => i % 4 === 0));
    assert.deepEqual([...image.exposureCorrect(red(rgba), { ...options, compiledQuirks: true, gray: true })],
        [...red(row)]);
    assert.deepEqual([...image.exposureCorrect(red(rgba), { ...options, gray: true })],
        [...red(image.exposureCorrect(rgba, options))]);
    corrected++;
}
assert.equal(corrected, 6);
assert.throws(() => image.exposureCorrect(pending.rgba, { ...pending.options, time: NaN }), RangeError);
assert.throws(() => image.exposureCorrect(pending.rgba, { ...pending.options, time: 0 }), RangeError);
assert.throws(() => image.exposureCorrect(new Uint8Array(3), pending.options), RangeError);
assert.throws(() => image.exposureCorrect(new Uint8Array(0), { ...pending.options, gray: true }), RangeError);
assert.throws(() => image.exposureCorrect(pending.rgba, { ...pending.options, gray: 1 }), RangeError);
console.log(`sensor formulas: ${compared + filtered + corrected} images, 5 return modes`);
