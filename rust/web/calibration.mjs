// Calibrate two spring-damper assemblies on the same displacement-controlled
// rig. The measured force includes preload and two known noise harmonics.
import { readFile } from "node:fs/promises";
import { factorSparseQr } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const rows = 80, frequency = 2, amplitude = 0.02;
const entries = [];
const samples = Array.from({ length: rows }, (_, i) => {
    const time = i / (rows * frequency);
    const theta = 2 * Math.PI * i / rows;
    const stroke = amplitude * Math.sin(theta);
    const speed = amplitude * 2 * Math.PI * frequency * Math.cos(theta);
    const noise = 0.25 * Math.sin(7 * theta) + 0.1 * Math.cos(9 * theta);
    entries.push([i, 0, stroke], [i, 1, speed], [i, 2, 1]);
    return { time, stroke, speed, noise };
});
const qr = await factorSparseQr(bytes, { rows, columns: 3, entries });
const assemblies = [
    { stiffness: 1200, damping: 35, preload: 4 },
    { stiffness: 850, damping: 60, preload: -2 },
];

// Over a full cycle the higher harmonics are orthogonal to the three fit
// columns. The exact least-squares residual consists of the noise alone.
const expectedNorm = Math.sqrt(rows / 2 * (0.25 ** 2 + 0.1 ** 2));
console.log("trial,time_s,stroke_m,speed_m_s,measured_N,fitted_N,residual_N,stiffness_N_m,damping_Ns_m,preload_N");
for (const [index, { stiffness, damping, preload }] of assemblies.entries()) {
    const trial = index + 1;
    const measured = samples.map(({ stroke, speed, noise }) =>
        stiffness * stroke + damping * speed + preload + noise);
    const { x: [k, c, bias], residualNorm } = qr.solve(measured);
    const gradient = [0, 0, 0];
    let sumSquares = 0;
    for (const [i, { time, stroke, speed }] of samples.entries()) {
        const fitted = k * stroke + c * speed + bias;
        const residual = measured[i] - fitted;
        sumSquares += residual ** 2;
        // At the minimum A^T times the residual must vanish.
        gradient[0] += stroke * residual;
        gradient[1] += speed * residual;
        gradient[2] += residual;
        console.log([trial, time, stroke, speed, measured[i], fitted, residual, k, c, bias].join(","));
    }
    const stationarity = Math.hypot(...gradient);
    console.error(JSON.stringify({ trial, storedEntries: qr.storedEntries, k, c, bias, residualNorm, stationarity }));
    if (!(Math.abs(k - stiffness) < 1e-8 && Math.abs(c - damping) < 1e-9 && Math.abs(bias - preload) < 1e-10
        && Math.abs(residualNorm - Math.sqrt(sumSquares)) < 1e-10
        && Math.abs(residualNorm - expectedNorm) < 1e-10 && stationarity < 1e-9)) {
        throw new Error(`Spring-damper calibration failed for trial ${trial}`);
    }
}
