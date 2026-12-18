// Two mirror-image tetrahedra share a fixed triangular face. Giving both
// tips the same downward velocity compresses one and stretches the other.
import { readFile } from "node:fs/promises";
import { createSpatialNetwork } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const density = 1200, young = 1.2e6, poisson = 0.25;
const shear = young / (2 * (1 + poisson)), bulk = young / (3 * (1 - 2 * poisson));
const constrained = bulk + 4 * shear / 3;
const alpha = 0.06, intercept = 2 * shear * 0.002 / Math.sqrt(3);
const volume = 1 / 6, mass = density * volume / 4, speed = 0.24;
const model = await createSpatialNetwork(bytes, {
    nodes: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, -1]]
        .map((position, i) => ({ position, fixed: i < 3 })),
    tetrahedra: [[0, 1, 2, 3], [0, 2, 1, 4]].map(ids => ({
        ids, density, young, poisson, druckerPrager: { intercept, alpha, dilatancy: 0 },
    })),
    gravity: [0, 0, 0], hhtAlpha: 0, tolerance: 1e-8,
});
model.initialize({ velocity: [0, 0, -speed, 0, 0, -speed] });

// With zero dilatancy the mean stress remains K times the axial strain.
// In the elastic region sqrt(J2) = 2G |strain| / sqrt(3). Intersect this
// line with the yield cone, then integrate the two force slopes to predict
// the turning point from the initial kinetic energy of each tip.
const cases = [-1, 1].map(sign => {
    const onset = intercept / (2 * shear / Math.sqrt(3) + sign * 3 * alpha * bulk);
    const slope = bulk * (1 - sign * 2 * Math.sqrt(3) * alpha);
    const atYield = constrained * onset;
    const remaining = mass * speed ** 2 / volume - constrained * onset ** 2;
    const target = onset + (Math.sqrt(atYield ** 2 + slope * remaining) - atYield) / slope;
    return { sign, onset, slope, target, peak: 0, onsetMeasured: null };
});

const dt = 0.0001;
let forceError = 0, stressError = 0;
console.log("time_s,case,strain_zz,stress_zz_Pa,pressure_Pa,equivalent_Pa,yield_Pa,tip_force_N,expected_N,dissipated_J");
for (let i = 0; i <= 270; i++) {
    if (i) model.step(dt);
    const { time, displacement } = model.state();
    for (const [id, test] of cases.entries()) {
        const { sign, onset, slope } = test;
        const { strain, stress, forces, material } = model.solid(id);
        const travel = -displacement[3 * id + 2]; // unit height
        test.peak = Math.max(test.peak, travel);
        if (Math.abs(material.plastic[2]) > 1e-10) test.onsetMeasured ??= travel;
        // After the tip reverses it unloads with the elastic modulus.
        const stressMagnitude = constrained * travel - (constrained - slope) * Math.max(0, test.peak - onset);
        const pressure = -bulk * sign * travel;
        const strength = Math.sqrt(3) * (intercept + 3 * alpha * pressure);
        const force = forces[3][2], expected = volume * stressMagnitude;
        forceError = Math.max(forceError, Math.abs(force - expected));
        stressError = Math.max(stressError, Math.abs(stress[2] - sign * stressMagnitude),
            Math.abs(material.yieldStress - strength), material.equivalentStress - strength);
        if (!(Math.abs(strain[2] - sign * travel) < 1e-10)) throw new Error("Unexpected tip kinematics");
        console.log([time, id ? "tension" : "compression", strain[2], stress[2], pressure,
            material.equivalentStress, material.yieldStress, force, expected, volume * material.dissipated].join(","));
    }
}
console.error(JSON.stringify({ cases, forceError, stressError }));
for (const { onset, onsetMeasured, peak, target } of cases) {
    if (!(onsetMeasured >= onset && onsetMeasured - onset <= speed * dt && Math.abs(peak - target) < 1e-7)) {
        throw new Error("Unexpected yield strain or peak excursion");
    }
}
if (!(forceError < 1e-5 && stressError < 1e-4 && cases[0].peak < cases[1].peak)) {
    throw new Error("Unexpected pressure dependence of the axial response");
}
