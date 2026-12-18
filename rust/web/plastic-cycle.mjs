// Strain-controlled pure shear of a perfectly plastic von Mises material.
// Preload to the positive plateau, then trace one closed hysteresis loop.
import { readFile } from "node:fs/promises";
import { createVonMises } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const young = 208e9, poisson = 0.3, elasticYield = 0.0015;
const model = await createVonMises(bytes, { young, poisson, elasticYield });
const shear = young / (2 * (1 + poisson));
// Tensor shear is half the engineering shear gamma, so q = sqrt(3) gamma/2.
const gammaYield = 2 * elasticYield / Math.sqrt(3);
const tauYield = shear * gammaYield;
const amplitude = 3 * gammaYield;
const expectedArea = 4 * tauYield * (amplitude - gammaYield);

// Each yield transition falls exactly on a sample. The first branch yields
// after gammaYield, and reverse loading spans twice that elastic strain.
const steps = 20;
const branches = [
    { name: "preload", start: 0, direction: 1, count: 3 * steps },
    { name: "reverse", start: 3, direction: -1, count: 6 * steps },
    { name: "reload", start: -3, direction: 1, count: 6 * steps },
];
let previous, preloaded, work = 0, maxStressError = 0, maxBalanceError = 0;
console.log("step,branch,gamma_xy,elastic_xy,plastic_xy,tau_Pa,exact_tau_Pa,equivalent_Pa," +
    "elastic_J_m3,dissipated_J_m3,work_J_m3");
let step = 0;
for (const { name, start, direction, count } of branches) {
    for (let i = previous ? 1 : 0; i <= count; i++) {
        const gamma = (start + direction * i / steps) * gammaYield;
        const state = model.update([0, 0, 0, gamma, 0, 0]);
        const tau = state.stress[3];
        const elasticSteps = start === 0 ? steps : 2 * steps;
        const initialTau = Math.sign(start) * tauYield;
        const exactTau = i < elasticSteps ? initialTau + direction * tauYield * i / steps : direction * tauYield;
        // The tangent jumps at yield. Check only the smooth sections.
        const slope = i < elasticSteps ? shear : 0;
        if (i !== elasticSteps && !(Math.abs(state.tangent[3 * 6 + 3] - slope) < 1e-9 * shear)) {
            throw new Error("Unexpected incremental shear stiffness");
        }
        maxStressError = Math.max(maxStressError, Math.abs(tau - exactTau),
            Math.abs(state.equivalentStress - Math.sqrt(3) * Math.abs(exactTau)),
            Math.abs(state.yieldStress - 2 * shear * elasticYield));
        if (previous) {
            work += 0.5 * (tau + previous.tau) * (gamma - previous.gamma);
            if (state.dissipated < previous.dissipated) throw new Error("Plastic dissipation decreased");
        }
        maxBalanceError = Math.max(maxBalanceError, Math.abs(work - state.elasticEnergy - state.dissipated),
            Math.abs(state.elasticEnergy - tau ** 2 / (2 * shear)));
        previous = { gamma, tau, work, plastic: state.plastic[3], dissipated: state.dissipated };
        console.log([step++, name, gamma, state.elastic[3], state.plastic[3], tau, exactTau,
            state.equivalentStress, state.elasticEnergy, state.dissipated, work].join(","));
    }
    if (name === "preload") preloaded = previous;
}

const loopArea = work - preloaded.work;
const loopDissipation = previous.dissipated - preloaded.dissipated;
console.error(JSON.stringify({ tauYield, expectedArea, loopArea, loopDissipation, maxStressError, maxBalanceError }));
if (!(maxStressError < 1e-9 * tauYield && maxBalanceError < 1e-9 * expectedArea
    && Math.abs(previous.plastic - preloaded.plastic) < 1e-12
    && Math.abs(loopArea - expectedArea) < 1e-9 * expectedArea
    && Math.abs(loopArea - loopDissipation) < 1e-9 * expectedArea)) {
    throw new Error("Unexpected yield plateau, loop closure or plastic work");
}
