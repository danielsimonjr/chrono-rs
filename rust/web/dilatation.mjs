// Linear state-based peridynamics from ChMatterPeriLinearElastic. Excite
// volumetric and trace-free vibrations of a free eight-node cube.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const source = await WebAssembly.compile(bytes);
const length = 0.1, horizon = 1.2 * length, volume = length ** 3;
const young = 1.2e6, density = 1200;
const corners = Array.from({ length: 8 }, (_, i) =>
    [1, 2, 4].map(bit => i & bit ? length / 2 : -length / 2));

// Only cube edges are within the horizon. Every corner sees three bonds,
// each weighted by horizon / length. Dilatation is the sum of edge strains.
const weightedVolume = 3 * horizon * length * volume;
const steps = 160, phase = 2 * Math.PI / steps, amplitude = 0.006;
async function run(poisson, volumetric) {
    const mode = volumetric ? "volumetric" : "deviatoric";
    const shape = volumetric ? [1, 1, 1] : [1, -1, 0];
    const bulk = young / (3 * (1 - 2 * poisson)), shear = young / (2 * (1 + poisson));
    // For edge strain e along axis j the tensile force is
    // V/L [K theta + 5 G (e - theta/3)]. Both ends move symmetrically.
    const modulus = volumetric ? 3 * bulk : 5 * shear;
    const omega = Math.sqrt(2 * modulus / (density * length ** 2));
    // Choose dt and the initial rate for exactly one discrete period of
    // symplectic Euler. The edge strain at step n is A sin(n phase).
    const dt = 2 * Math.sin(phase / 2) / omega;
    const rate = amplitude * Math.sin(phase) / dt;
    const nodes = corners.map(position => ({
        position, volume, velocity: position.map((x, j) => x * shape[j] * rate),
    }));
    const model = await createPeridynamics(source, { nodes, young, density, horizon, linearElastic: { poisson } });
    let strainError = 0, forceError = 0, energyError = 0;
    for (let i = 0; i <= steps; i++) {
        if (i) model.step(dt);
        const state = model.state(), fields = model.linearState();
        const e = amplitude * Math.sin(i * phase);
        const theta = volumetric ? 3 * e : 0;
        // Chrono averages the two endpoint force densities. This gives
        // V K theta²/4 in uniform dilation and 5 V G e²/2 for [e,-e,0].
        const energy = volume * (volumetric ? bulk * theta ** 2 / 4 : 2.5 * shear * e ** 2);
        for (const [id, field] of fields.entries()) {
            if (!(Math.abs(field.weightedVolume - weightedVolume) < 1e-14 && state.bonds.length === 12)) {
                throw new Error("Unexpected cube neighborhood");
            }
            strainError = Math.max(strainError, Math.abs(field.dilatation - theta));
            energyError = Math.max(energyError, Math.abs(field.elasticEnergy - energy));
            const { position, force } = state.nodes[id];
            for (let j = 0; j < 3; j++) {
                const initial = corners[id][j];
                const expectedForce = -Math.sign(initial) * volume / length * modulus * e * shape[j];
                strainError = Math.max(strainError, Math.abs(position[j] / initial - 1 - e * shape[j]));
                forceError = Math.max(forceError, Math.abs(force[j] - expectedForce));
            }
        }
        energyError = Math.max(energyError, Math.abs(state.elasticEnergy - 8 * energy));
        const strain = state.nodes[7].position[0] * 2 / length - 1;
        console.log([poisson, mode, state.time, strain, e, fields[7].dilatation, theta,
            fields[7].weightedVolume, state.elasticEnergy, 8 * energy].join(","));
    }
    console.error(JSON.stringify({ poisson, mode, frequencyHz: omega / (2 * Math.PI), strainError, forceError, energyError }));
    if (!(strainError < 1e-10 && forceError < 1e-7 && energyError < 1e-9)) {
        throw new Error(`Unexpected ${mode} response for Poisson ratio ${poisson}`);
    }
}

console.log("poisson,mode,time_s,strain_x,exact_strain_x,dilatation,exact_dilatation,weighted_volume_m5,elastic_J,exact_J");
for (const poisson of [0, 0.25, 0.4]) {
    await run(poisson, true);
    await run(poisson, false);
}
