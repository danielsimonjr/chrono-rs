// A fixed-end ChMatterPeriSprings chain excited in two longitudinal modes.
// The higher mode decays faster because each dashpot acts on relative speed.
import { readFile } from "node:fs/promises";
import { createPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const spans = 8, spacing = 0.1, volume = 0.001, density = 1000;
const mass = density * volume, stiffness = 10000, damping = 10, dt = 0.001;

// For mode j, the spring and damping operators both have eigenvalue
// lambda_j = 4 sin²(j pi / 2N) times their single-bond coefficient.
function mode(j, kick) {
    const shape = i => Math.sin(j * Math.PI * i / spans);
    const lambda = 4 * Math.sin(j * Math.PI / (2 * spans)) ** 2;
    const omega2 = stiffness * lambda / mass;
    const decay = 1 - dt * damping * lambda / mass;
    // The velocity-first Euler recurrence is
    // q[n+1] = (1 + decay - dt² omega²) q[n] - decay q[n-1].
    // Its two roots have modulus sqrt(decay) and opposite phase.
    const modulus = Math.sqrt(decay);
    const phase = Math.acos((1 + decay - dt ** 2 * omega2) / (2 * modulus));
    const q = n => dt * kick * modulus ** (n + 1) * Math.sin(n * phase) / Math.sin(phase);
    return { shape, lambda, kick, q };
}
const modes = [mode(1, 0.16), mode(3, 0.09)];
const nodes = Array.from({ length: spans + 1 }, (_, i) => {
    const fixed = i === 0 || i === spans;
    const speed = fixed ? 0 : modes.reduce((sum, m) => sum + m.kick * m.shape(i), 0);
    return { position: [i * spacing, 0, 0], volume, fixed, velocity: [speed, 0, 0] };
});
const chain = await createPeridynamics(bytes, {
    nodes, density, horizon: 1.1 * spacing, springs: { stiffness, damping },
});

let positionError = 0, speedError = 0, forceError = 0, energyError = 0;
console.log("time_s,midpoint_m,analytic_midpoint_m,mode1_m,mode3_m,left_reaction_N,elastic_J,analytic_elastic_J");
for (let n = 0; n <= 400; n++) {
    if (n && chain.step(dt) !== 0) throw new Error("Unexpected broken spring");
    const state = chain.state();
    if (state.bonds.length !== spans) throw new Error("Expected only nearest-neighbor bonds");
    const q = modes.map(m => m.q(n));
    const v = modes.map((m, j) => n ? (q[j] - m.q(n - 1)) / dt : m.kick);
    // The squared norm of each discrete sine vector is N/2. Orthogonality
    // removes the mixed term in the total elastic energy.
    const energy = spans * stiffness / 4 * modes.reduce((sum, m, j) => sum + m.lambda * q[j] ** 2, 0);
    energyError = Math.max(energyError, Math.abs(state.elasticEnergy - energy));
    for (const [i, node] of state.nodes.entries()) {
        let displacement = 0, speed = 0, force = 0;
        for (const [j, m] of modes.entries()) {
            displacement += m.shape(i) * q[j];
            speed += m.shape(i) * v[j];
            const factor = i === 0 ? m.shape(1) : i === spans ? m.shape(spans - 1) : -m.lambda * m.shape(i);
            force += factor * (stiffness * q[j] + damping * v[j]);
        }
        positionError = Math.max(positionError, Math.abs(node.position[0] - i * spacing - displacement));
        speedError = Math.max(speedError, Math.abs(node.velocity[0] - speed));
        forceError = Math.max(forceError, Math.abs(node.force[0] - force));
    }
    const midpoint = state.nodes[spans / 2].position[0] - spacing * spans / 2;
    console.log([state.time, midpoint, q[0] - q[1], ...q, state.nodes[0].force[0], state.elasticEnergy, energy].join(","));
}
console.error(JSON.stringify({ positionError, speedError, forceError, energyError }));
if (!(positionError < 1e-10 && speedError < 1e-9 && forceError < 1e-7 && energyError < 1e-10)) {
    throw new Error("Spring chain disagrees with the two-mode solution");
}
