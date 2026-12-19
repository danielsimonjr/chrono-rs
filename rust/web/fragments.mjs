// Pull two particles apart until their bond breaks, then apply equal
// inward forces briefly. The detached particles coast, collide and rebound.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const volume = 0.001, density = 1000, young = 5000, rest = 0.1, maxStretch = 0.02;
const mass = density * volume, initialRate = 0.4, radius = 0.049, restitution = 0.8;
const model = await createPeridynamics(bytes, {
    nodes: [-1, 1].map(sign => ({
        position: [sign * rest / 2, 0, 0], velocity: [sign * initialRate / 2, 0, 0], volume,
    })),
    horizon: 0.15, young, density, damping: 0, maxStretch,
    contact: { radius, restitution, friction: 0, recovery: 0 },
});

// The relative oscillator has reduced mass m/2. For symplectic Euler,
// extension at step n is A sin(n theta). The bond resists one final
// step after crossing the stretch limit, then the particles fly freely.
const dt = 0.0002, push = 60, start = 60, duration = 40;
const stiffness = 6 * young * volume / rest ** 2;
const theta = 2 * Math.asin(dt * Math.sqrt(2 * stiffness / mass) / 2);
const amplitude = initialRate * dt / Math.sin(theta);
const crossing = Math.floor(Math.asin(maxStretch * rest / amplitude) / theta) + 1;
const releaseRate = amplitude * (Math.sin((crossing + 1) * theta) - Math.sin(crossing * theta)) / dt;
const approach = 2 * push * duration * dt / mass - releaseRate;
const rebound = restitution * approach;
const expectedImpulse = mass * (approach + rebound) / 2;

let fractureStep, impactStep, impulse, maxMomentumError = 0;
let rate = initialRate, distance = rest;
console.log("time_s,distance_m,relative_speed_m_s,push_N,broken,contact_impulse_Ns,kinetic_J");
for (let i = 1; i <= 220; i++) {
    const force = i > start && i <= start + duration ? push : 0;
    const count = model.step(dt, [force, 0, 0, -force, 0, 0]);
    const { nodes: [a, b], bonds: [bond], time } = model.state();
    const impacts = model.impacts();
    if (count !== Number(i === crossing + 1)) throw new Error("Unexpected fracture step");
    if (count) fractureStep = i;
    if (!(bond.broken === (i > crossing) && a.boundary === bond.broken && b.boundary === bond.broken)) {
        throw new Error("Unexpected fragment boundary or bond state");
    }
    const nextRate = b.velocity[0] - a.velocity[0];
    if (impacts.length) {
        const hit = impacts[0];
        if (!(impacts.length === 1 && impactStep === undefined && i > start + duration
            && hit.a === 0 && hit.b === 1 && Math.abs(hit.normal[0] - 1) < 1e-9
            && Math.abs(hit.penetration - (2 * radius - distance)) < 1e-9
            && Math.abs(rate + approach) < 1e-9 && Math.abs(nextRate - rebound) < 1e-9)) {
            throw new Error("Unexpected fragment impact geometry or restitution");
        }
        impactStep = i;
        impulse = hit.impulse[0];
    }
    rate = nextRate;
    distance = b.position[0] - a.position[0];
    const kinetic = 0.5 * mass * (a.velocity[0] ** 2 + b.velocity[0] ** 2);
    maxMomentumError = Math.max(maxMomentumError, mass * Math.abs(a.velocity[0] + b.velocity[0]));
    console.log([time, distance, rate, force, Number(bond.broken), impacts[0]?.impulse[0] ?? 0, kinetic].join(","));
}
console.error(JSON.stringify({ fractureStep, impactStep, approach, rebound, impulse, expectedImpulse, maxMomentumError }));
if (!(distance > rest && Math.abs(rate - rebound) < 1e-9 && maxMomentumError < 1e-10
    && Math.abs(impulse - expectedImpulse) < 1e-9)) {
    throw new Error("Fragment separation, momentum or impulse check failed");
}
