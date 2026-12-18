// A downward velocity impulse compresses a unit right tetrahedron with
// its base fixed. Follow the tip until its axial force first unloads to zero.
import { readFile } from "node:fs/promises";
import { createSpatialNetwork } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const density = 1200, young = 1.2e6, poisson = 0.25, elasticYield = 0.002;
const model = await createSpatialNetwork(bytes, {
    nodes: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
        .map((position, i) => ({ position, fixed: i < 3 })),
    tetrahedra: [{ ids: [0, 1, 2, 3], density, young, poisson, elasticYield }],
    gravity: [0, 0, 0], hhtAlpha: 0, tolerance: 1e-8,
});

// Positive compression equals minus the axial strain for a unit height.
// The elastic constrained modulus is K + 4G/3. Past yield the deviatoric
// stress is capped, leaving only K as the slope on continued compression.
const volume = 1 / 6, mass = density * volume / 4;
const bulk = young / (3 * (1 - 2 * poisson)), shear = young / (2 * (1 + poisson));
const constrained = bulk + 4 * shear / 3;
const targetPeak = 0.005, excess = targetPeak - elasticYield;
const yieldStressZ = constrained * elasticYield;
// Choose the initial kinetic energy by integrating the bilinear loading law.
const initialEnergy = volume * (0.5 * yieldStressZ * elasticYield + yieldStressZ * excess
    + 0.5 * bulk * excess ** 2);
const initialSpeed = Math.sqrt(2 * initialEnergy / mass);
model.initialize({ velocity: [0, 0, -initialSpeed] });

const dt = 0.0001;
let peak = 0, maxForceError = 0, maxEnergyError = 0, previous, unloaded, dissipated;
console.log("time_s,compression_m,tip_vz_m_s,force_N,analytic_force_N,plastic_zz,equivalent_Pa,elastic_J,dissipated_J");
for (let i = 0; i <= 1000; i++) {
    if (i) model.step(dt);
    const { time, displacement, velocity } = model.state();
    const { material, strain, forces } = model.solid(0);
    const compression = -displacement[2], force = forces[3][2];
    peak = Math.max(peak, compression);
    // Elastic unloading retains the peak plastic strain until reverse yield.
    const plastic = Math.max(0, peak - elasticYield);
    const expected = volume * (constrained * compression - 4 * shear * plastic / 3);
    const elastic = volume * material.elasticEnergy;
    dissipated = volume * material.dissipated;
    const kinetic = 0.5 * mass * velocity[2] ** 2;
    maxForceError = Math.max(maxForceError, Math.abs(force - expected));
    maxEnergyError = Math.max(maxEnergyError, Math.abs(kinetic + elastic + dissipated - initialEnergy));
    if (!(Math.abs(strain[2] + compression) < 1e-10 && Math.abs(material.plastic[2] + 2 * plastic / 3) < 1e-9
        && material.equivalentStress <= 2 * shear * elasticYield + 1e-6)) {
        throw new Error("Unexpected constrained strain or von Mises yield state");
    }
    console.log([time, compression, velocity[2], force, expected, material.plastic[2],
        material.equivalentStress, elastic, dissipated].join(","));
    if (previous && previous.force > 0 && force <= 0) {
        const fraction = previous.force / (previous.force - force);
        unloaded = previous.compression + fraction * (compression - previous.compression);
        break;
    }
    previous = { force, compression };
}

const expectedSet = (1 - bulk / constrained) * excess;
const expectedLoss = volume * (4 * shear / 3) * elasticYield * excess;
console.error(JSON.stringify({ peak, unloaded, expectedSet, dissipated, expectedLoss, maxForceError, maxEnergyError }));
if (!(Math.abs(peak - targetPeak) < 1e-7 && Math.abs(unloaded - expectedSet) < 1e-7
    && Math.abs(dissipated - expectedLoss) < 1e-4 && maxForceError < 1e-5 && maxEnergyError < 1e-4)) {
    throw new Error("Unexpected peak compression, residual set, force or energy balance");
}
