// Two connected beam sections under a harmonic tip force. Compare with
// the original six-element cantilever across the first two bending peaks.
import { readFile } from "node:fs/promises";
import { createAssembly, createDynamics } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const range = (n, start = 0) => Array.from({ length: n }, (_, i) => start + i);
function section(start, count) {
    const nodes = range(count + 1, start).map(i => ({
        position: [i / 3, 0, 0], fixed: i === 0, force: [0, i === 6 ? 0.001 : 0, 0],
    }));
    const beams = range(count).map(a => ({
        a, b: a + 1, up: [0, 1, 0], ea: 2000, gj: 10, eiy: 8, eiz: 2,
        massPerLength: 2, polarInertiaPerLength: 0.02,
    }));
    return { nodes, beams };
}
const full = await createDynamics(source, { ...section(0, 6), modes: 4 });
const joined = await createAssembly(source, {
    modes: 4,
    parts: [
        { ...section(0, 3), boundary: range(6, 12), connect: range(6), retain: 6 },
        { ...section(3, 3), boundary: range(6), connect: range(6), retain: 6 },
    ],
});
const damping = { alpha: 0.05, beta: 0.002 };
console.log("frequency_Hz,full_amplitude_m,assembled_amplitude_m,full_phase_rad,assembled_phase_rad");
let peak = 0, maxDifference = 0;
for (let i = 0; i <= 500; i++) {
    const hz = i / 500;
    const reference = full.harmonic(hz, damping);
    const response = joined.harmonic(hz, damping);
    const x = reference.real[31], y = reference.imaginary[31];
    const a = joined.expand(response.real)[1][19], b = joined.expand(response.imaginary)[1][19];
    peak = Math.max(peak, Math.hypot(x, y));
    maxDifference = Math.max(maxDifference, Math.hypot(x - a, y - b));
    console.log([hz, Math.hypot(x, y), Math.hypot(a, b), Math.atan2(y, x), Math.atan2(b, a)]
        .map(value => value.toFixed(12)).join(","));
}
console.error(JSON.stringify({ fullHz: full.modes.map(m => m.frequency),
    assembledHz: joined.modes.map(m => m.frequency), peak, maxDifference }));
if (!(maxDifference / peak < 0.01)) throw new Error("Excessive component reduction error");
