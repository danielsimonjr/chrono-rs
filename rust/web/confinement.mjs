// Direct shear under three confining pressures. With zero dilatancy,
// holding the initial normal strains fixed preserves the mean stress.
import { readFile } from "node:fs/promises";
import { createDruckerPrager } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const young = 50e6, poisson = 0.25, cohesion = 20000, phi = Math.PI / 6;
const shear = young / (2 * (1 + poisson)), bulk = young / (3 * (1 - 2 * poisson));
// ChContinuumDruckerPrager::SetFromMohrCoulomb, inner approximation.
const denominator = Math.sqrt(3) * (3 - Math.sin(phi));
const alpha = 2 * Math.sin(phi) / denominator;
const intercept = 6 * cohesion * Math.cos(phi) / denominator;

console.log("pressure_Pa,gamma_xy,tau_Pa,analytic_tau_Pa,mean_stress_Pa,yield_function_Pa,plastic_xy," +
    "dissipated_J_m3,analytic_dissipated_J_m3");
for (const pressure of [0, 50000, 100000]) {
    const model = await createDruckerPrager(source, {
        young, poisson, cohesion, phi, inner: true, dilatancy: 0,
    });
    // In compression I1 = -3p. Pure shear gives sqrt(J2) = |tau|, so
    // the strength increases by 3 alpha p relative to unconfined shear.
    const normal = -pressure / (3 * bulk);
    const strength = intercept + 3 * alpha * pressure;
    const yieldStrain = strength / shear, finalStrain = 0.01;
    const initialEnergy = pressure ** 2 / (2 * bulk);
    let previous, shearWork = 0, maxStressError = 0, maxEnergyError = 0;
    for (let i = 0; i <= 120; i++) {
        // Sample the exact transition so the trapezoid rule integrates
        // both straight branches of the stress-strain curve exactly.
        const gamma = i <= 40 ? yieldStrain * i / 40
            : yieldStrain + (finalStrain - yieldStrain) * (i - 40) / 80;
        const state = model.update([normal, normal, normal, gamma, 0, 0]);
        const tau = state.stress[3];
        const expected = Math.min(shear * gamma, strength);
        const plastic = Math.max(0, gamma - yieldStrain);
        const dissipation = strength * plastic;
        if (previous) shearWork += 0.5 * (tau + previous.tau) * (gamma - previous.gamma);
        previous = { gamma, tau };
        maxStressError = Math.max(maxStressError, Math.abs(tau - expected),
            Math.abs(state.meanStress + pressure), Math.abs(state.radius - expected),
            Math.abs(state.yieldFunction - (expected - strength)));
        maxEnergyError = Math.max(maxEnergyError, Math.abs(state.dissipated - dissipation),
            Math.abs(initialEnergy + shearWork - state.elasticEnergy - state.dissipated));
        if (!(Math.abs(state.plastic[3] - plastic) < 1e-11)) throw new Error("Unexpected plastic shear strain");
        console.log([pressure, gamma, tau, expected, state.meanStress, state.yieldFunction,
            state.plastic[3], state.dissipated, dissipation].join(","));
    }
    console.error(JSON.stringify({ pressure, strength, yieldStrain, maxStressError, maxEnergyError }));
    if (!(maxStressError < 1e-5 && maxEnergyError < 1e-7)) {
        throw new Error(`Drucker-Prager strength or work balance failed at ${pressure} Pa`);
    }
}
