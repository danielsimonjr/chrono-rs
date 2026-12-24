// Small impact test inspired by demo_PERI_fracture.cpp. A heavy sphere
// strikes a brittle particle block supported by a stationary floor.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const args = process.argv.slice(2);
const compare = args.includes("--compare");
const file = args.find(arg => arg !== "--compare") ?? new URL("chrono_rs.wasm", import.meta.url);
const source = await WebAssembly.compile(await readFile(file));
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
const young = 3e6;
const nodeMass = density * volume, totalMass = nodes.length * nodeMass + mass;
const initialEnergy = mass * (speed ** 2 / 2 + gravity * height)
    + nodeMass * gravity * nodes.reduce((sum, node) => sum + node.position[2], 0);

// Independently compute each energy term from geometry and velocities.
// With equal volumes each family volume is its node count times V.
function energyError(state, ball, normalization, measured) {
    const family = new Uint32Array(nodes.length).fill(1);
    for (const { a, b, broken } of state.bonds) {
        if (broken && normalization === "intact") continue;
        family[a]++;
        family[b]++;
    }
    let elastic = 0;
    for (const { a, b, broken, rest } of state.bonds) {
        if (broken) continue;
        const p = state.nodes[a].position, q = state.nodes[b].position;
        const stretch = Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) / rest - 1;
        elastic += 3 * young * volume * (1 / family[a] + 1 / family[b]) * stretch ** 2;
    }
    const rotation = 0.2 * mass * ballRadius ** 2 * Math.hypot(...ball.spin) ** 2;
    let translation = 0.5 * mass * Math.hypot(...ball.velocity) ** 2;
    let potential = mass * gravity * ball.position[2];
    for (const node of state.nodes) {
        translation += 0.5 * nodeMass * Math.hypot(...node.velocity) ** 2;
        potential += nodeMass * gravity * node.position[2];
    }
    return Math.max(Math.abs(translation - measured.translation), Math.abs(rotation - measured.rotation),
        Math.abs(potential - measured.potential), Math.abs(elastic - measured.elastic),
        Math.abs(translation + rotation + potential + elastic - measured.total));
}

async function run(normalization, damping, recovery) {
    const model = await createPeridynamics(source, {
        nodes, density, young, normalization, horizon: 1.6 * spacing, damping, maxStretch: 0.015,
        gravity: [0, 0, -gravity],
        contact: { radius, friction: 0, restitution: 0, recovery },
        obstacles: [
            { type: "sphere", position: [0, 0, height], velocity: [0, 0, -speed], radius: ballRadius, mass },
            { type: "box", position: [0, 0, -0.025], lengths: [1, 1, 0.05] },
        ],
    });
    const bondCount = model.state().bonds.length;
    const samples = [];
    let peakEnergy = 0, finalEnergy, rebound, maxEnergyError = 0;
    let ballImpulse = 0, floorImpulse = 0, broken = 0, impactTime, maxError = 0;
    for (let i = 1; i <= 600; i++) {
        broken += model.step(dt);
        // Impulses act on endpoint b. The floor reaction has the opposite
        // sign from the impulse on the fixed box.
        for (const { b, impulse } of model.impacts()) {
            if (b === nodes.length) {
                impactTime ??= i * dt;
                ballImpulse += impulse[2];
            }
            if (b === nodes.length + 1) floorImpulse -= impulse[2];
        }
        const state = model.state();
        const [ball] = model.obstacles();
        const energy = model.energy();
        maxEnergyError = Math.max(maxEnergyError, energyError(state, ball, normalization, energy));
        finalEnergy = energy.total;
        peakEnergy = Math.max(peakEnergy, finalEnergy);
        rebound = ball.velocity[2];
        const momentum = mass * rebound;
        const total = momentum + nodeMass * state.nodes.reduce((sum, n) => sum + n.velocity[2], 0);
        // Internal impulses cancel in the system balance. For the striker
        // alone its contact impulse remains.
        const initial = -mass * speed;
        const error = Math.max(Math.abs(momentum - (initial - mass * gravity * state.time + ballImpulse)),
            Math.abs(total - (initial - totalMass * gravity * state.time + floorImpulse)));
        maxError = Math.max(maxError, error);
        if (state.bonds.filter(b => b.broken).length !== broken) throw new Error("Inconsistent fracture count");
        if (i % 5 === 0) samples.push({ time: state.time, z: ball.position[2], vz: rebound,
            elastic: energy.elastic, broken, ballImpulse, floorImpulse, total, energy: finalEnergy, error });
    }
    console.error(JSON.stringify({ normalization, bondCount, broken, impactTime, ballImpulse, floorImpulse,
        maxError, maxEnergyError, initialEnergy, peakEnergy, finalEnergy, rebound }));
    if (!(Math.abs(impactTime - gap / speed) < 3 * dt && broken > 0 && broken < bondCount
        && ballImpulse > 0.1 && floorImpulse > 0.1 && maxError < 1e-7 && maxEnergyError < 1e-9)) {
        throw new Error("Unexpected impact, fracture, energy or vertical momentum balance");
    }
    return { samples, peakEnergy, finalEnergy, rebound };
}

if (compare) {
    // Light damping exposes the change in surviving bond stiffness when
    // the intact family shrinks. Reference normalization freezes that count.
    const intact = await run("intact", 1e-5, 0.2);
    const reference = await run("reference", 1e-5, 0.2);
    console.log("time_s,initial_J,intact_J,reference_J,intact_broken,reference_broken," +
        "intact_vz_m_s,reference_vz_m_s,intact_momentum_error_Ns,reference_momentum_error_Ns");
    for (const [i, a] of intact.samples.entries()) {
        const b = reference.samples[i];
        console.log([a.time, initialEnergy, a.energy, b.energy, a.broken, b.broken, a.vz, b.vz, a.error, b.error].join(","));
    }
    if (!(reference.peakEnergy < intact.peakEnergy && reference.peakEnergy <= initialEnergy + 1e-6
        && reference.finalEnergy < initialEnergy)) {
        throw new Error("Reference normalization did not reduce the post-fracture energy peak");
    }
} else {
    const { samples, peakEnergy, finalEnergy, rebound } = await run("intact", 0.0008, 0);
    console.log("time_s,striker_z_m,striker_vz_m_s,elastic_J,broken_bonds,ball_impulse_Ns,floor_reaction_Ns,system_momentum_Ns,total_J");
    for (const row of samples) {
        console.log([row.time, row.z, row.vz, row.elastic, row.broken,
            row.ballImpulse, row.floorImpulse, row.total, row.energy].join(","));
    }
    if (!(rebound > 0 && rebound < speed && finalEnergy < initialEnergy && peakEnergy <= initialEnergy + 1e-6)) {
        throw new Error("Unexpected striker rebound or mechanical energy");
    }
}
