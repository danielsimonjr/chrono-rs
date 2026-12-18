// Two isolated peridynamic bonds. A gentle pull produces sustained
// oscillation, while a stronger pull breaks the second bond in tension.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const young = 12000, density = 1200, volume = 0.001, rest = 0.1, maxStretch = 0.02;
const gentle = 0.15, strong = 0.3;
const pair = (y, speed) => [-1, 1].map(sign => ({
    position: [sign * rest / 2, y, 0], velocity: [sign * speed / 2, 0, 0], volume,
}));
const model = await createPeridynamics(bytes, {
    nodes: [...pair(0, gentle), ...pair(0.5, strong)],
    horizon: 0.15, young, density, damping: 0, maxStretch,
});

// With two equal volumes per neighborhood, ChMatterPeriBB's normalized
// stiffness is 6 E V / L². Relative motion has reduced mass rho V / 2.
const k = 6 * young * volume / rest ** 2;
const omega = Math.sqrt(k / (density * volume / 2));
const steps = 400, theta = 2 * Math.PI / steps;
const dt = 2 * Math.sin(theta / 2) / omega;
// Closed-form extension for symplectic Euler, with x(0)=0 and x(1)=dt*v.
const amplitude = speed => speed * dt / Math.sin(theta);
const extension = (speed, i) => amplitude(speed) * Math.sin(i * theta);
const crossing = Math.floor(Math.asin(maxStretch * rest / amplitude(strong)) / theta) + 1;
// The over-stretched bond supplies one last impulse on the following step.
const fracture = crossing + 1;
const release = extension(strong, fracture);
const separationRate = (release - extension(strong, crossing)) / dt;

let maxPositionError = 0, maxForceError = 0, maxEnergyError = 0;
console.log("time_s,intact_extension_m,intact_exact_m,second_extension_m,second_exact_m," +
    "second_tension_N,elastic_J,pending_fractures,new_fractures,broken");
for (let i = 0; i <= steps; i++) {
    const count = i ? model.step(dt) : 0;
    const { time, nodes, bonds, elasticEnergy, pendingFractures } = model.state();
    const broken = i >= fracture;
    const second = bonds.find(b => b.a === 2 && b.b === 3);
    if (!(bonds.length === 2 && second?.broken === broken && bonds.filter(b => b.broken).length === Number(broken)
        && nodes[2].boundary === broken && nodes[3].boundary === broken
        && pendingFractures === Number(i === crossing) && count === Number(i === fracture))) {
        throw new Error(`Unexpected bond or boundary state at step ${i}`);
    }
    const firstLength = nodes[1].position[0] - nodes[0].position[0];
    const secondLength = nodes[3].position[0] - nodes[2].position[0];
    const x = extension(gentle, i);
    const y = broken ? release + (i - fracture) * dt * separationRate : extension(strong, i);
    const tension = broken ? 0 : k * y;
    const expectedEnergy = 0.5 * k * (x ** 2 + (broken ? 0 : y ** 2));
    maxPositionError = Math.max(maxPositionError, Math.abs(firstLength - rest - x), Math.abs(secondLength - rest - y));
    maxForceError = Math.max(maxForceError, Math.abs(nodes[0].force[0] - k * x),
        Math.abs(nodes[1].force[0] + k * x), Math.abs(nodes[2].force[0] - tension), Math.abs(nodes[3].force[0] + tension));
    maxEnergyError = Math.max(maxEnergyError, Math.abs(elasticEnergy - expectedEnergy));
    console.log([time, firstLength - rest, x, secondLength - rest, y, nodes[2].force[0],
        elasticEnergy, pendingFractures, count, Number(broken)].join(","));
}
console.error(JSON.stringify({ crossing, fracture, separationRate, maxPositionError, maxForceError, maxEnergyError }));
if (!(maxPositionError < 1e-10 && maxForceError < 1e-8 && maxEnergyError < 1e-10)) {
    throw new Error("Bond motion, force or elastic energy failed analytical checks");
}
