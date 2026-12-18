// A free regular tetrahedron translates while expanding and contracting.
// A 60-degree rigid rotation separates the element axes from world axes.
import { readFile } from "node:fs/promises";
import { createSpatialNetwork } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const a = 0.5, density = 1000, young = 12500, poisson = 0.25;
const reference = [[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]]
    .map(p => p.map(x => a * x));
const model = await createSpatialNetwork(bytes, {
    nodes: reference.map(position => ({ position })),
    tetrahedra: [{ ids: [0, 1, 2, 3], density, young, poisson }],
    gravity: [0, 0, 0], hhtAlpha: 0, tolerance: 1e-8,
});
const c = Math.cos(Math.PI / 3), s = Math.sin(Math.PI / 3);
const rotated = reference.map(([x, y, z]) => [c * x - s * y, s * x + c * y, z]);
const drift = [0.12, -0.04, 0.05], amplitude = 0.02;
const displacement = rotated.flatMap((p, i) => p.map((x, j) => (1 + amplitude) * x - reference[i][j]));
const velocity = reference.flatMap(() => drift);

// At uniform dilation e, stress is E e/(1-2 nu) along each axis. The
// shape gradient of node i is X_i/(4 a²), so its restoring force is
// -V stress R X_i/(4 a²). Each node carries one quarter of the mass.
const volume = 8 * a ** 3 / 3, mass = density * volume / 4;
const modulus = young / (1 - 2 * poisson);
const omega = Math.sqrt(modulus / (density * a ** 2));
const initialEnergy = 1.5 * volume * modulus * amplitude ** 2;

function run(steps, output) {
    const dt = 2 * Math.PI / (omega * steps);
    model.initialize({ displacement, velocity });
    let positionError = 0, stressError = 0, forceError = 0, energyError = 0;
    for (let i = 0; i <= steps; i++) {
        if (i) model.step(dt);
        const { time, displacement: u, velocity: v } = model.state();
        const { strain, stress, forces } = model.solid(0);
        const exact = amplitude * Math.cos(omega * time);
        // Newmark's phase increment for an undamped oscillator allows the
        // force and stress checks to exclude time discretization error.
        const discrete = amplitude * Math.cos(2 * i * Math.atan(omega * dt / 2));
        const normalStress = modulus * discrete;
        let kinetic = 0, elastic = 0;
        for (let j = 0; j < 6; j++) {
            elastic += 0.5 * volume * strain[j] * stress[j];
            stressError = Math.max(stressError, Math.abs(stress[j] - (j < 3 ? normalStress : 0)));
        }
        for (let node = 0; node < 4; node++) {
            for (let axis = 0; axis < 3; axis++) {
                const k = 3 * node + axis, x = rotated[node][axis];
                const expected = drift[axis] * time + (1 + exact) * x;
                positionError = Math.max(positionError, Math.abs(reference[node][axis] + u[k] - expected));
                forceError = Math.max(forceError, Math.abs(forces[node][axis] + volume * normalStress * x / (4 * a ** 2)));
                kinetic += 0.5 * mass * (v[k] - drift[axis]) ** 2;
            }
        }
        energyError = Math.max(energyError, Math.abs(kinetic + elastic - initialEnergy));
        if (output) console.log([time, strain[0], exact, stress[0], modulus * exact,
            kinetic, elastic, kinetic + elastic].join(","));
    }
    console.error(JSON.stringify({ steps, positionError, stressError, forceError, energyError }));
    if (!(stressError < 1e-5 && forceError < 1e-5 && energyError < 1e-6)) {
        throw new Error("Unexpected tetrahedron stress, restoring force or breathing-mode energy");
    }
    return positionError;
}

console.log("time_s,strain_xx,exact_strain,stress_xx_Pa,exact_stress_Pa,kinetic_J,elastic_J,internal_mode_energy_J");
const errors = [run(80, false), run(160, false), run(320, true)];
for (let i = 1; i < errors.length; i++) {
    if (!(Math.abs(Math.log2(errors[i - 1] / errors[i]) - 2) < 0.03)) {
        throw new Error("Expected second-order convergence of tetrahedron motion");
    }
}
