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
        electronNoise: (rgbd, width, height, { time = 0.512, darkCurrents, gains, readNoise, seed = 1234 } = {}) =>
            physical(3, rgbd, width, height, [time, ...rgb(darkCurrents, 1), ...rgb(gains, 0.1), ...rgb(readNoise, 0)], seed),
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
