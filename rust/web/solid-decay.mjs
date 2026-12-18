// Rayleigh damping of the translating, rotated tetrahedron in solid-motion.
// Compare its center velocity and breathing strain to two analytical modes.
import { readFile } from "node:fs/promises";
import { createSpatialNetwork } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const a = 0.5, density = 1000, young = 12500, poisson = 0.25;
const alpha = 0.8, beta = 0.012;
const points = [[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]].map(p => p.map(x => a * x));
const model = await createSpatialNetwork(bytes, {
    nodes: points.map(position => ({ position })),
    tetrahedra: [{ ids: [0, 1, 2, 3], density, young, poisson, alpha, beta }],
    gravity: [0, 0, 0], hhtAlpha: 0, tolerance: 1e-8,
});
const drift = [0.12, -0.04, 0.05], amplitude = 0.02;
const c = Math.cos(Math.PI / 3), s = Math.sin(Math.PI / 3);
const displacement = points.flatMap(([x, y, z], i) =>
    [c * x - s * y, s * x + c * y, z].map((v, j) => (1 + amplitude) * v - points[i][j]));
const velocity = points.flatMap(() => drift);
const volume = 8 * a ** 3 / 3, mass = density * volume / 4;
const modulus = young / (1 - 2 * poisson);
const omega2 = modulus / (density * a ** 2);
const decay = (alpha + beta * omega2) / 2;
const wd = Math.sqrt(omega2 - decay ** 2);
const initialEnergy = 2 * mass * Math.hypot(...drift) ** 2 + 1.5 * volume * modulus * amplitude ** 2;

function run(steps, output) {
    const dt = 1 / steps;
    model.initialize({ displacement, velocity });
    let driftError = 0, strainError = 0, forceError = 0, balanceError = 0;
    let previous, lost = 0;
    for (let i = 0; i <= steps; i++) {
        if (i) model.step(dt);
        const { time, displacement: u, velocity: v } = model.state();
        const { strain, stress, forces, dampingForces, totalForces } = model.solid(0);
        const center = drift.map((_, j) => (v[j] + v[j + 3] + v[j + 6] + v[j + 9]) / 4);
        // Translation only sees mass damping. The breathing mode also
        // sees stiffness damping, with initial strain rate zero.
        const exactCenter = drift.map(x => x * Math.exp(-alpha * time));
        const exactStrain = amplitude * Math.exp(-decay * time)
            * (Math.cos(wd * time) + decay / wd * Math.sin(wd * time));
        driftError = Math.max(driftError, ...center.map((x, j) => Math.abs(x - exactCenter[j])));
        strainError = Math.max(strainError, Math.abs(strain[0] - exactStrain));

        const kinetic = 0.5 * mass * v.reduce((sum, x) => sum + x * x, 0);
        const elastic = 0.5 * volume * strain.reduce((sum, x, j) => sum + x * stress[j], 0);
        const energy = kinetic + elastic;
        for (let k = 0; k < 12; k++) {
            const node = Math.floor(k / 3), j = k % 3;
            const damper = dampingForces[node][j];
            const expected = -mass * (alpha * v[k] + beta * omega2 * (v[k] - center[j]));
            forceError = Math.max(forceError, Math.abs(damper - expected),
                Math.abs(totalForces[node][j] - forces[node][j] - damper));
            // Average-acceleration Newmark balances energy against the
            // work of the mean endpoint damping force over each increment.
            if (previous) lost -= 0.5 * (previous.dampingForces[node][j] + damper) * (u[k] - previous.u[k]);
        }
        previous = { u, dampingForces };
        balanceError = Math.max(balanceError, Math.abs(energy + lost - initialEnergy));
        if (output) console.log([time, center[0], exactCenter[0], strain[0], exactStrain, energy, lost].join(","));
    }
    console.error(JSON.stringify({ steps, driftError, strainError, forceError, balanceError, lost }));
    if (!(forceError < 1e-6 && balanceError < 1e-6 && lost > 0.75 * initialEnergy && lost < initialEnergy)) {
        throw new Error("Unexpected Rayleigh damping force or mechanical energy balance");
    }
    return { driftError, strainError };
}

console.log("time_s,center_vx_m_s,exact_vx_m_s,strain_xx,exact_strain,mechanical_J,dissipated_J");
const results = [run(100, false), run(200, false), run(400, true)];
if (!(results[2].driftError < 2e-8 && results[2].strainError < 4e-6)) {
    throw new Error("Fine trajectory exceeds velocity or strain tolerance");
}
for (const key of ["driftError", "strainError"]) {
    for (let i = 1; i < results.length; i++) {
        const order = Math.log2(results[i - 1][key] / results[i][key]);
        if (!(Math.abs(order - 2) < 0.05)) throw new Error(`Unexpected convergence for ${key}`);
    }
}
