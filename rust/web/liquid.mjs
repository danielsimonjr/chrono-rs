// Viscous relaxation in a 3 x 3 x 3 liquid cloud. The outer layers slide
// past one another while the whole cloud translates at constant speed.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spacing = 0.025, horizon = 1.65 * spacing, density = 1000;
const volume = spacing ** 3, mass = volume * density, drift = 0.05, shear = 0.2;
const nodes = [];
for (let z = -1; z <= 1; z++) {
    for (let y = -1; y <= 1; y++) {
        for (let x = -1; x <= 1; x++) {
            nodes.push({ position: [x * spacing, y * spacing, z * spacing],
                velocity: [drift + z * shear, 0, 0], volume });
        }
    }
}

// Suppress pressure so that all relative kinetic energy loss comes from
// viscosity. The evolving density still determines each interaction volume.
const viscosity = 20, dt = 0.0002;
const model = await createPeridynamics(bytes, {
    nodes, density, horizon, liquid: { viscosity, pressureStiffness: 0 },
});
const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const poly6 = 315 / (64 * Math.PI * horizon ** 9);
const laplacian = 45 / (Math.PI * horizon ** 6);
const initialEnergy = 0.5 * mass * 18 * shear ** 2;
let previousEnergy = initialEnergy, expectedEnergy = initialEnergy;
let maxDensityError = 0, maxMomentumError = 0, maxEnergyError = 0;
console.log("time_s,bottom_vx_m_s,top_vx_m_s,center_density_kg_m3,relative_kinetic_J,viscous_loss_W,momentum_x_Ns");
for (let step = 0; step <= 250; step++) {
    if (step) model.step(dt);
    const state = model.state(), fields = model.liquidState();
    const particles = state.nodes;
    if (state.bonds.length !== 0) throw new Error("Liquid particles acquired permanent bonds");

    // Independent all-pairs density sum, including the particle itself.
    const volumes = particles.map(({ position }, i) => {
        let rho = 0;
        for (const other of particles) {
            const r = distance(position, other.position);
            rho += mass * poly6 * Math.max(0, horizon ** 2 - r ** 2) ** 3;
        }
        maxDensityError = Math.max(maxDensityError, Math.abs(fields[i].density - rho));
        if (!(fields[i].pressure === 0 && Math.abs(fields[i].volume * rho - mass) < 1e-12)) {
            throw new Error("Unexpected pressure or particle mass");
        }
        return mass / rho;
    });

    let energy = 0, power = 0, forceSquared = 0;
    const momentum = [0, 0, 0];
    for (const [i, particle] of particles.entries()) {
        const { position, velocity, force } = particle;
        for (let k = 0; k < 3; k++) momentum[k] += mass * velocity[k];
        energy += 0.5 * mass * Math.hypot(velocity[0] - drift, velocity[1], velocity[2]) ** 2;
        forceSquared += Math.hypot(...force) ** 2;
        // Equal and opposite viscous forces dissipate power proportional
        // to the squared relative velocity. Count each pair once.
        for (let j = 0; j < i; j++) {
            const r = distance(position, particles[j].position);
            const weight = laplacian * Math.max(0, horizon - r);
            power += viscosity * volumes[i] * volumes[j] * weight * distance(velocity, particles[j].velocity) ** 2;
        }
    }
    maxMomentumError = Math.max(maxMomentumError, distance(momentum, [nodes.length * mass * drift, 0, 0]));
    maxEnergyError = Math.max(maxEnergyError, Math.abs(energy - expectedEnergy));
    if (!(energy <= previousEnergy + 1e-13)) throw new Error("Viscosity increased kinetic energy");
    // Expand the kinetic energy after the explicit velocity increment.
    expectedEnergy = energy - dt * power + 0.5 * dt ** 2 * forceSquared / mass;
    previousEnergy = energy;
    const mean = start => particles.slice(start, start + 9).reduce((sum, p) => sum + p.velocity[0], 0) / 9;
    console.log([state.time, mean(0), mean(18), fields[13].density, energy, power, momentum[0]].join(","));
}
console.error(JSON.stringify({ initialEnergy, finalEnergy: previousEnergy, maxDensityError, maxMomentumError, maxEnergyError }));
if (!(previousEnergy < 0.1 * initialEnergy && maxDensityError < 1e-8 && maxMomentumError < 1e-10 && maxEnergyError < 1e-10)) {
    throw new Error("Liquid density, momentum or viscous dissipation check failed");
}
