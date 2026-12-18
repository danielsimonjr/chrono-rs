// Steady advection and diffusion of a tracer on a unit interval. A fixed
// inlet concentration feeds a perfect sink at the outlet. Check the two
// nonsymmetric solvers against the analytical boundary layer and each other.
import { readFile } from "node:fs/promises";
import { solveSparse } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const speed = 1, diffusivity = 0.2;
const peclet = speed / diffusivity;
const exact = x => 1 - Math.expm1(peclet * x) / Math.expm1(peclet);

// Centered differences for -D c'' + u c' = 0. Eliminate the fixed values
// c(0) = 1 and c(1) = 0, leaving one unknown per interior node.
function assemble(cells) {
    const h = 1 / cells, n = cells - 1;
    const diffusion = diffusivity / h ** 2, transport = speed / (2 * h);
    const entries = [], rhs = Array(n).fill(0);
    const initial = Array.from({ length: n }, (_, i) => 1 - (i + 1) * h);
    rhs[0] = diffusion + transport;
    for (let i = 0; i < n; i++) {
        if (i > 0) entries.push([i, i - 1, -diffusion - transport]);
        entries.push([i, i, 2 * diffusion]);
        if (i + 1 < n) entries.push([i, i + 1, -diffusion + transport]);
    }
    return { entries, rhs, initial };
}

const methods = ["gmres", "bicgstab"];
const previous = new Map();
console.log("cells,x,exact,gmres,bicgstab,gmres_error,bicgstab_error");
for (const cells of [16, 32, 64, 128]) {
    const system = assemble(cells);
    const profiles = [];
    for (const method of methods) {
        const { x, iterations, relativeResidual } = await solveSparse(bytes, {
            ...system, method, tolerance: 1e-11, maxIterations: 4000, restart: 30,
        });
        const c = [1, ...x, 0];
        profiles.push(c);
        const error = Math.max(...c.map((value, i) => Math.abs(value - exact(i / cells))));
        const order = previous.has(method) ? Math.log2(previous.get(method) / error) : null;
        previous.set(method, error);

        // No internal sources. Centered advective and diffusive fluxes must
        // sum to the same value at every interface, including the boundaries.
        const flux = c.slice(1).map((right, i) =>
            speed * (right + c[i]) / 2 - diffusivity * cells * (right - c[i]));
        const spread = Math.max(...flux) - Math.min(...flux);
        console.error(JSON.stringify({ cells, method, iterations, relativeResidual, error, order, spread }));
        if (!(c.length === cells + 1 && relativeResidual <= 1e-11 && spread < 1e-8
            && error < 1 / cells ** 2 && (order === null || Math.abs(order - 2) < 0.1))) {
            throw new Error(`${method} failed flux balance, residual or grid convergence at ${cells} cells`);
        }
    }
    const [gmres, bicgstab] = profiles;
    for (let i = 0; i <= cells; i++) {
        const x = i / cells, reference = exact(x);
        if (!(Math.abs(gmres[i] - bicgstab[i]) < 1e-8)) throw new Error("Solver profiles disagree");
        console.log([cells, x, reference, gmres[i], bicgstab[i],
            gmres[i] - reference, bicgstab[i] - reference].join(","));
    }
}
