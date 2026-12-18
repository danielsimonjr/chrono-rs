// Small impact test inspired by demo_PERI_fracture.cpp. A heavy sphere
// strikes a brittle particle block supported by a stationary floor.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spacing = 0.025, volume = spacing ** 3, radius = 0.4 * spacing;
const density = 1800, gravity = 9.81, dt = 0.00002;
const nodes = [];
for (let layer = 0; layer < 3; layer++) {
    for (let i = -2; i <= 2; i++) {
        for (let j = -2; j <= 2; j++) {
            nodes.push({
                position: [spacing * i, spacing * j, radius + layer * spacing], volume,
                boundary: layer !== 1 || Math.abs(i) === 2 || Math.abs(j) === 2,
            });
        }
    }
}

const speed = 5, mass = 0.5, ballRadius = 0.03, gap = 0.005;
const height = 2 * radius + 2 * spacing + ballRadius + gap;
const model = await createPeridynamics(bytes, {
    nodes, density, young: 3e6, horizon: 1.6 * spacing, damping: 0.0008, maxStretch: 0.015,
    gravity: [0, 0, -gravity],
    contact: { radius, friction: 0, restitution: 0, recovery: 0 },
    obstacles: [
        { type: "sphere", position: [0, 0, height], velocity: [0, 0, -speed], radius: ballRadius, mass },
        { type: "box", position: [0, 0, -0.025], lengths: [1, 1, 0.05] },
    ],
});
const nodeMass = density * volume, totalMass = nodes.length * nodeMass + mass;
const bondCount = model.state().bonds.length;
const initialEnergy = mass * (speed ** 2 / 2 + gravity * height)
    + nodeMass * gravity * nodes.reduce((sum, node) => sum + node.position[2], 0);
const specificEnergy = body => 0.5 * Math.hypot(...body.velocity) ** 2 + gravity * body.position[2];
let peakEnergy = 0, finalEnergy, rebound;
let ballImpulse = 0, floorImpulse = 0, broken = 0, impactTime, maxError = 0;
console.log("time_s,striker_z_m,striker_vz_m_s,elastic_J,broken_bonds,ball_impulse_Ns,floor_reaction_Ns,system_momentum_Ns,total_J");
for (let i = 1; i <= 600; i++) {
    broken += model.step(dt);
    // Impulses act on endpoint b. A floor impulse on the particles is
    // therefore the negative of the reported impulse on the fixed box.
    for (const { b, impulse } of model.impacts()) {
        if (b === nodes.length) {
            impactTime ??= i * dt;
            ballImpulse += impulse[2];
        }
        if (b === nodes.length + 1) floorImpulse -= impulse[2];
    }
    const state = model.state();
    const [ball] = model.obstacles();
    const spinEnergy = 0.2 * mass * ballRadius ** 2 * Math.hypot(...ball.spin) ** 2;
    finalEnergy = state.elasticEnergy + mass * specificEnergy(ball) + spinEnergy
        + nodeMass * state.nodes.reduce((sum, node) => sum + specificEnergy(node), 0);
    peakEnergy = Math.max(peakEnergy, finalEnergy);
    rebound = ball.velocity[2];
    const momentum = mass * ball.velocity[2];
    const total = momentum + nodeMass * state.nodes.reduce((sum, n) => sum + n.velocity[2], 0);
    // All bond forces and all particle-sphere impulses cancel in the full
    // system balance. For the striker alone its contact impulse remains.
    const initial = -mass * speed;
    maxError = Math.max(maxError,
        Math.abs(momentum - (initial - mass * gravity * state.time + ballImpulse)),
        Math.abs(total - (initial - totalMass * gravity * state.time + floorImpulse)));
    if (state.bonds.filter(b => b.broken).length !== broken) throw new Error("Inconsistent fracture count");
    if (i % 5 === 0) console.log([state.time, ball.position[2], ball.velocity[2], state.elasticEnergy, broken,
        ballImpulse, floorImpulse, total, finalEnergy].join(","));
}
console.error(JSON.stringify({ bondCount, broken, impactTime, ballImpulse, floorImpulse, maxError,
    initialEnergy, peakEnergy, finalEnergy, rebound }));
if (!(Math.abs(impactTime - gap / speed) < 3 * dt && broken > 0 && broken < bondCount
    && rebound > 0 && rebound < speed && finalEnergy < initialEnergy && peakEnergy <= initialEnergy + 1e-6
    && ballImpulse > 0.1 && floorImpulse > 0.1 && maxError < 1e-7)) {
    throw new Error("Unexpected impact, fracture, energy or vertical momentum balance");
}
