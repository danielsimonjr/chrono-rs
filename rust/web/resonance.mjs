// Excite the third longitudinal mode of a chain of 512 masses between
// fixed supports. Measure displacement near the first antinode.
import { readFile } from "node:fs/promises";
import { factorHarmonic } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const source = await WebAssembly.compile(bytes);
const size = 512, mode = 3;
const k = 1e6, m = 0.2, alpha = 0.4, beta = 0.001;
const stiffness = [], mass = [];
const theta = mode * Math.PI / (size + 1);
const shape = Float64Array.from({ length: size }, (_, i) => Math.sin((i + 1) * theta));
const sensor = Math.round((size + 1) / (2 * mode)) - 1;
const observation = new Float64Array(size);
observation[sensor] = 1;
for (let i = 0; i < size; i++) {
    mass.push([i, i, m]);
    stiffness.push([i, i, 2 * k]);
    if (i > 0) stiffness.push([i - 1, i, -k], [i, i - 1, -k]);
}

// With a unit-amplitude sinusoidal force profile, each complex response
// is the mode shape divided by a single complex dynamic stiffness.
const modalStiffness = 4 * k * Math.sin(theta / 2) ** 2;
const damping = alpha * m + beta * modalStiffness;
const naturalHz = Math.sqrt(modalStiffness / m) / (2 * Math.PI);
const dampingRatio = damping / (2 * Math.sqrt(m * modalStiffness));
const peakHz = naturalHz * Math.sqrt(1 - 2 * dampingRatio ** 2);
let maxError = 0, maxAdjointError = 0, peakAmplitude = 0, measuredPeakHz = 0;

console.log("frequency_Hz,real_m,imaginary_m,amplitude_m,analytic_amplitude_m,phase_rad,analytic_phase_rad,relative_error");
for (let step = -40; step <= 40; step++) {
    const frequency = naturalHz * (1 + step / 100);
    const omega = 2 * Math.PI * frequency;
    const factor = await factorHarmonic(source, { size, stiffness, mass, frequency, alpha, beta });
    const { real, imaginary } = factor.solve(shape);
    const a = modalStiffness - m * omega ** 2, b = damping * omega;
    const scale = 1 / (a * a + b * b);
    const expected = shape[sensor] * Math.sqrt(scale);
    const phase = Math.atan2(imaginary[sensor], real[sensor]);
    const amplitude = Math.hypot(real[sensor], imaginary[sensor]);
    if (amplitude > peakAmplitude) {
        peakAmplitude = amplitude;
        measuredPeakHz = frequency;
    }

    // Reuse this frequency's factors. If A^H w = e_sensor, then w^H f
    // must reproduce the sensor response to the real modal load f.
    const adjoint = factor.solveAdjoint(observation);
    let error = 0, sensorReal = 0, sensorImaginary = 0;
    for (let i = 0; i < size; i++) {
        error = Math.max(error, Math.hypot(real[i] - shape[i] * a * scale,
            imaginary[i] + shape[i] * b * scale) / expected);
        sensorReal += adjoint.real[i] * shape[i];
        sensorImaginary -= adjoint.imaginary[i] * shape[i];
    }
    maxError = Math.max(maxError, error);
    maxAdjointError = Math.max(maxAdjointError,
        Math.hypot(sensorReal - real[sensor], sensorImaginary - imaginary[sensor]) / expected);
    console.log([frequency, real[sensor], imaginary[sensor], amplitude, expected, phase,
        Math.atan2(-b, a), error].join(","));
}
console.error(JSON.stringify({ naturalHz, peakHz, measuredPeakHz, peakAmplitude, maxError, maxAdjointError }));
if (!(maxError < 1e-8 && maxAdjointError < 1e-8 && Math.abs(measuredPeakHz - peakHz) <= naturalHz / 200)) {
    throw new Error("Unexpected resonance frequency, mode shape or adjoint response");
}
