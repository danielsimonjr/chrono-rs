// Where would a unit tracer release most affect a downstream sensor?
// Reuse one sparse LU factorization for a moving source and its adjoint.
import { readFile } from "node:fs/promises";
import { factorSparse } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const cells = 128, size = cells - 1, h = 1 / cells;
const speed = 1, diffusivity = 0.2;
const sensor = 0.625, detector = sensor * cells - 1;

// -D c'' + u c' = source, with zero concentration at both ends. The
// centered advection term makes the two off-diagonals unequal.
const diffusion = diffusivity / h ** 2, transport = speed / (2 * h);
const entries = [];
for (let i = 0; i < size; i++) {
    if (i > 0) entries.push([i, i - 1, -diffusion - transport]);
    entries.push([i, i, 2 * diffusion]);
    if (i + 1 < size) entries.push([i, i + 1, -diffusion + transport]);
}
const lu = await factorSparse(bytes, { size, entries });

// A^T w = e_detector gives c_detector = w^T source for every source.
// A unit point release has strength 1/h in the cell containing it.
const observation = new Float64Array(size);
observation[detector] = 1;
const influence = lu.solveTranspose(observation);

// Continuous Green's function from matching two exponential profiles at
// the source, with continuous concentration and a unit jump in flux.
function reference(source) {
    const low = Math.min(source, sensor), high = Math.max(source, sensor);
    const pe = speed / diffusivity;
    return Math.expm1(pe * low) * (Math.exp(pe) - Math.exp(pe * high))
        / (speed * Math.exp(pe * source) * Math.expm1(pe));
}

const rhs = new Float64Array(size);
let maxDifference = 0, maxGridError = 0, peak = 0;
console.log("source_x,sensor_x,direct,adjoint,continuous,adjoint_minus_direct,discretization_error");
for (let i = 0; i < size; i++) {
    rhs[i] = 1 / h;
    const direct = lu.solve(rhs)[detector];
    rhs[i] = 0;
    const source = (i + 1) * h;
    const adjoint = influence[i] / h;
    const exact = reference(source);
    maxDifference = Math.max(maxDifference, Math.abs(adjoint - direct));
    maxGridError = Math.max(maxGridError, Math.abs(direct - exact));
    if (influence[i] > influence[peak]) peak = i;
    console.log([source, sensor, direct, adjoint, exact, adjoint - direct, direct - exact].join(","));
}
console.error(JSON.stringify({ storedEntries: lu.storedEntries, directSolves: size, transposeSolves: 1,
    peakSource: (peak + 1) * h, maxDifference, maxGridError }));
if (!(peak === detector && maxDifference < 1e-11 && maxGridError < 1e-4)) {
    throw new Error("Sensor influence disagrees with direct solves or the analytical solution");
}
