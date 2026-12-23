// Portable camera filters. Keep staging buffers inside a private Wasm instance
// so a frame survives subsequent operations, memory growth and scene resets.
const check = ok => {
    if (!ok) throw new RangeError("Invalid camera filter parameters or frame");
};
const limit = 1 << 21;
const size = n => Number.isInteger(n) && n > 0 && n <= limit;
const layoutId = layout => {
    check(layout === "hwc" || layout === "chw");
    return layout === "hwc" ? 1 : 2;
};

// The candidate, the reference and an optional label as one byte input.
function pair(candidate, reference, width, height, label = new Uint8Array(0)) {
    check(size(width) && size(height) && size(width * height) && 8 * width * height <= 4 * limit);
    check(label.length <= 4096);
    for (const image of [candidate, reference]) {
        check((image instanceof Uint8Array || image instanceof Uint8ClampedArray) && image.length === 4 * width * height);
    }
    const bytes = new Uint8Array(candidate.length + reference.length + label.length);
    bytes.set(candidate);
    bytes.set(reference, candidate.length);
    bytes.set(label, 2 * candidate.length);
    return bytes;
}

export async function createImageFilters(source) {
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const { exports: wasm } = await WebAssembly.instantiate(module);
    check(typeof wasm.image_input === "function");

    function run(input, Input, Output, command, ...args) {
        const floats = Input === Float32Array;
        check(floats ? input instanceof Float32Array || input instanceof Float64Array
            : input instanceof Uint8Array || input instanceof Uint8ClampedArray);
        check(input.length > 0 && input.length <= 4 * limit);
        const addr = wasm.image_input(floats, input.length) >>> 0;
        check(addr);
        new Input(wasm.memory.buffer, addr, input.length).set(input);
        const count = command(...args);
        check(count > 0);
        const ptr = wasm.image_output(Output === Float32Array) >>> 0;
        return new Output(wasm.memory.buffer, ptr, count).slice();
    }

    function sample(values, mode, width, height, channels, factor) {
        check(size(width) && size(height) && width * height <= limit && size(factor));
        check(size(channels) && channels <= 4 && width * height * channels === values?.length);
        const Type = mode === 2 ? Float32Array : Uint8Array;
        return run(values, Type, Type, wasm.image_sample, mode, width, height, channels, factor);
    }
    // The filters that differ between the back-ends of chrono_sensor.
    function cpu({ formulas = "cuda", ...unknown } = {}) {
        check(Object.keys(unknown).length === 0 && ["cuda", "cpu"].includes(formulas));
        return Number(formulas === "cpu");
    }
    function noise(rgba, mode, a, b, seed, options) {
        check(Number.isFinite(a) && Number.isFinite(b) && b >= 0 && (mode === 0 || a >= 0));
        check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
        return run(rgba, Uint8Array, Uint8Array, wasm.image_noise, mode, a, b, seed, cpu(options));
    }
    // Filters of a physics-based camera on RGBA floats with the distance in the fourth channel.
    function physical(kind, rgbd, width, height, parameters, seed = 0) {
        check(size(width) && size(height) && rgbd?.length === 4 * width * height);
        check(parameters.length <= 10 && parameters.every(Number.isFinite));
        check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
        const list = [...parameters, ...new Array(10 - parameters.length).fill(0)];
        return run(rgbd, Float32Array, Float32Array, wasm.image_physical, kind, width, height, ...list, seed);
    }
    const rgb = (v, fill) => v === undefined ? [fill, fill, fill] : Array.from(v);
    const bytes = (values, format, min = 0, max = 0) =>
        run(values, Float32Array, Uint8Array, wasm.image_bytes, format, min, max);
    return {
        // The defaults are the ones of the ChPhysCameraSensor constructor.
        defocus(rgbd, width, height, { focalLength = 0.012, focusDistance = 3, fNumber = 1.6, pixelSize = 5.86e-6,
            gain = 4, bias = 0, compiledQuirks = false } = {}) {
            check(typeof compiledQuirks === "boolean");
            return physical(0, rgbd, width, height,
                [focalLength, focusDistance, fNumber, pixelSize, gain, bias, Number(compiledQuirks)]);
        },
        vignette: (rgbd, width, height, { focalLength = 0.012, sensorWidth = 0.013, gain = 2 } = {}) =>
            physical(1, rgbd, width, height, [focalLength, sensorWidth, gain]),
        expose: (rgbd, width, height, { fNumber = 1.6, time = 0.512, pixelSize = 5.86e-6, light = 250, efficiencies,
            gain = 1e7 } = {}) =>
            physical(2, rgbd, width, height, [fNumber, time, pixelSize, light, ...rgb(efficiencies, 1), gain]),
        // A negative count of electrons has no shot noise; compiledQuirks gives the NaN of the kernel.
        electronNoise(rgbd, width, height, { time = 0.512, darkCurrents, gains, readNoise, seed = 1234,
            compiledQuirks = false } = {}) {
            check(typeof compiledQuirks === "boolean");
            const values = [time, ...rgb(darkCurrents, 1), ...rgb(gains, 0.1), ...rgb(readNoise, 0)];
            return physical(compiledQuirks ? 7 : 3, rgbd, width, height, values, seed);
        },
        response(rgbd, width, height, { curve = "linear", iso = 100, gains, biases, gamma = 1 } = {}) {
            const kind = ["gamma", "sigmoid", "linear"].indexOf(curve);
            check(kind >= 0);
            return physical(4 + kind, rgbd, width, height, [iso, ...rgb(gains, 1), ...rgb(biases, 0), gamma]);
        },
        // ChFilterCameraExposureCorrect: exposure time in seconds. With `gray`
        // the bytes are an R8 image, one byte per pixel.
        exposureCorrect(rgba, { a0, a1, a2, b0, b1, b2, time, compiledQuirks = false, gray = false }) {
            const values = [a0, a1, a2, b0, b1, b2, time];
            check(values.every(Number.isFinite) && typeof compiledQuirks === "boolean" && typeof gray === "boolean");
            return run(rgba, Uint8Array, Uint8Array, wasm.image_exposure_correct, ...values, compiledQuirks, gray);
        },
        // ChSensorImageCompare: CompareRGBA8 with its report text and
        // MakeAbsDiffRGBA8, for two RGBA8 images of width by height pixels.
        compare(candidate, reference, width, height, { threshold = 2, label = "" } = {}) {
            check(Number.isInteger(threshold) && threshold >= 0 && threshold < 2 ** 32 && typeof label === "string");
            const text = new TextEncoder().encode(label);
            const bytes = run(pair(candidate, reference, width, height, text), Uint8Array, Uint8Array,
                wasm.image_compare, width, height, threshold, text.length);
            const v = new Float64Array(bytes.buffer, 0, 22);
            const four = k => Array.from(v.slice(4 * k, 4 * k + 4));
            return {
                width, height, threshold, rmse: four(0), mae: four(1), maxAbs: four(2), bias: four(3),
                rmseRgb: v[16], maeRgb: v[17], maxAbsRgb: v[18], biasRgb: v[19], psnrRgb: v[20],
                fracOverThreshold: v[21], report: new TextDecoder().decode(bytes.subarray(176)),
            };
        },
        absDiff(candidate, reference, width, height, { gain = 1 } = {}) {
            check(Number.isFinite(gain));
            return run(pair(candidate, reference, width, height), Uint8Array, Uint8Array, wasm.image_abs_diff,
                width, height, gain);
        },
        grayscale: (rgba, options) => run(rgba, Uint8Array, Uint8Array, wasm.image_grayscale, cpu(options)),
        rgbFloat: rgba => run(rgba, Uint8Array, Float32Array, wasm.image_float, 0),
        rgbaTensor: (rgba, layout = "hwc") => run(rgba, Uint8Array, Float32Array, wasm.image_float, layoutId(layout)),
        tensorRgba: (values, layout = "hwc") => bytes(values, layoutId(layout)),
        rgba8: values => bytes(values, 0),
        normalRgba: normals => bytes(normals, 3),
        depthRgba(depth, range) {
            if (range === undefined) return bytes(depth, 4);
            check(range?.length === 2 && Number.isFinite(range[0]) && Number.isFinite(range[1]));
            return bytes(depth, 5, range[0], range[1]);
        },
        normalize(values, add, mult) {
            check(Number.isFinite(add) && Number.isFinite(mult));
            return run(values, Float32Array, Float32Array, wasm.image_normalize, add, mult);
        },
        downsampleRgba: (rgba, w, h, factor) => sample(rgba, 0, w, h, 4, factor),
        downsampleFloat: (values, w, h, channels, factor) => sample(values, 2, w, h, channels, factor),
        gaussianRgba: (rgba, w, h, factor) => sample(rgba, 1, w, h, 4, factor),
        gaussianNoise: (rgba, mean, stdev, seed, options) => noise(rgba, 0, mean, stdev, seed, options),
        pixelNoise: (rgba, slope, intercept, seed, options) =>
            noise(rgba, 1, slope, intercept, seed, options),
    };
}

// ChPhysCameraSensor: the filter chain of a physics-based camera with the parameters that the sensor derives. Filters
// are { defocus, vignetting, aggregator, noise, response } switches; the control and model parameters start at the
// values of the C++ constructor. compiledQuirks keeps the FPN seed 1234 after setModel, as the compiled sensor does,
// and the one Gaussian tap of a blur shrunk to one pixel.
const three = (v, fill) => {
    const list = v === undefined ? [fill, fill, fill] : Array.from(v);
    check(list.length === 3 && list.every(Number.isFinite));
    return list;
};

export const physFilterNames = ["defocus", "vignetting", "aggregator", "noise", "response"];

// The filter switches of a ChPhysCameraSensor as bits.
export function physFilterBits(filters) {
    check(filters && typeof filters === "object" && Object.keys(filters).every(k => physFilterNames.includes(k)));
    check(Object.values(filters).every(v => typeof v === "boolean"));
    return physFilterNames.reduce((sum, name, i) => sum + (filters[name] ? 1 << i : 0), 0);
}

// SetCtrlParameters: f-number, exposure time (s), ISO, focal length and focus distance (m).
export function physControl({ fNumber = 1.6, exposureTime = 0.512, iso = 100, focalLength = 0.012,
    focusDistance = 3 } = {}) {
    const values = [fNumber, exposureTime, iso, focalLength, focusDistance];
    check(values.every(Number.isFinite));
    return values;
}

// SetModelParameters: sizes in metres; curve "gamma", "sigmoid" or "linear".
export function physModel({ sensorWidth = 0.013, pixelSize = 5.86e-6, maxSceneLight = 250, efficiencies, defocusGain = 4,
    defocusBias = 0, vignettingGain = 2, aggregatorGain = 1e7, curve = "linear", gamma = 1, responseGains,
    responseBiases, darkCurrents, noiseGains, readNoise, fpnSeed = 1234 } = {}) {
    const kind = ["gamma", "sigmoid", "linear"].indexOf(curve);
    check(kind >= 0 && Number.isInteger(fpnSeed) && fpnSeed >= 0 && fpnSeed <= 0xffffffff);
    const values = [sensorWidth, pixelSize, maxSceneLight, ...three(efficiencies, 1), defocusGain,
        defocusBias, vignettingGain, aggregatorGain, kind, gamma, ...three(responseGains, 1),
        ...three(responseBiases, 0), ...three(darkCurrents, 1), ...three(noiseGains, 0.1), ...three(readNoise, 0)];
    check(values.every(Number.isFinite));
    return { values, fpnSeed };
}

export async function createPhysCamera(source, { width, height, lens = "pinhole", radial = [0, 0, 0], filters = {},
    motionBlur = false, updateRate = 30, compiledQuirks = false, ...unknown } = {}) {
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const { exports: wasm } = await WebAssembly.instantiate(module);
    check(Object.keys(unknown).length === 0 && typeof wasm.phys_camera_new === "function");
    const bits = physFilterBits(filters);
    check(typeof motionBlur === "boolean");
    check(typeof compiledQuirks === "boolean" && Number.isInteger(width) && Number.isInteger(height));
    check(size(width) && size(height) && width * height <= limit && radial?.length === 3);
    const code = ["pinhole", "fov", "radial"].indexOf(lens);
    check(code >= 0 && Array.from(radial).every(Number.isFinite) && Number.isFinite(updateRate));
    check(wasm.phys_camera_new(width, height, code, ...radial, bits, motionBlur, updateRate));
    check(wasm.phys_camera_quirks(compiledQuirks));
    const input = values => {
        const addr = wasm.image_input(true, values.length) >>> 0;
        check(addr);
        new Float32Array(wasm.memory.buffer, addr, values.length).set(values);
    };
    const frame = (rgbd, seed) => {
        check((rgbd instanceof Float32Array || rgbd instanceof Float64Array) && rgbd.length === 4 * width * height);
        check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
        input(rgbd);
    };
    return {
        width, height,
        setControl(control) { check(wasm.phys_camera_control(...physControl(control))); },
        setModel(model) {
            const { values, fpnSeed } = physModel(model);
            input(values);
            check(wasm.phys_camera_model(fpnSeed));
        },
        // { fov, collectionWindow, lag, filterCount, noiseSeed, intrinsic, compiledIntrinsic, filterParameters }:
        // the parameters that each filter holds, as filterParameters of PhysCamera in Rust.
        state() {
            const count = wasm.phys_camera_state();
            check(count === 59);
            const v = new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, count).slice();
            const matrix = k => [0, 1, 2].map(i => Array.from(v.slice(k + 3 * i, k + 3 * i + 3)));
            return { fov: v[0], collectionWindow: v[1], lag: v[2], filterCount: v[3], noiseSeed: v[4],
                intrinsic: matrix(5), compiledIntrinsic: matrix(14), filterParameters: Array.from(v.slice(23)) };
        },
        // The RGBA floats before the last filter, from RGBD floats with the distance in metres.
        develop(rgbd, seed) {
            frame(rgbd, seed);
            const count = wasm.phys_camera_develop(seed, false);
            check(count === rgbd.length);
            return new Float32Array(wasm.memory.buffer, wasm.image_output(true) >>> 0, count).slice();
        },
        // The RGBA16 image of the sensor.
        capture(rgbd, seed) {
            frame(rgbd, seed);
            const count = wasm.phys_camera_develop(seed, true);
            check(count === rgbd.length);
            const bytes = new Uint8Array(wasm.memory.buffer, wasm.image_output(false) >>> 0, 2 * count).slice();
            return new Uint16Array(bytes.buffer);
        },
        memoryBytes: () => wasm.memory.buffer.byteLength,
    };
}
