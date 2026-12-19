// Initial strike from src/demos/peridynamics/demo_PERI_fracture.cpp.
// Stop before the falling block reaches the floor.
import { readFile } from "node:fs/promises";
import { createPeridynamics, fillPeridynamics } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const cloud = await fillPeridynamics(source, {
    type: "box", lengths: [3, 1.5, 3], spacing: 3 / 25, position: [0, -3.4, 0],
    horizonFactor: 1.6, collisionFactor: 0.4,
});
const radius = 0.7, mass = 23000 * 4 * Math.PI * radius ** 3 / 3;
const speed = 40.5, gravity = 9.81, dt = 0.000025;
const model = await createPeridynamics(source, {
    ...cloud, density: 1000, young: 3e9, damping: 1e-5, maxStretch: 0.005,
    gravity: [0, -gravity, 0], contact: { ...cloud.contact, friction: 0.4 },
    obstacles: [
        { type: "box", position: [0, -7.5, 0], lengths: [20, 1, 20] },
        { type: "sphere", position: [0, -1.5, 0], velocity: [0, -speed, 0], radius, mass },
    ],
});

// Both bodies fall with equal acceleration. The center node of the top
// layer is directly below the striker. Contact uses start-of-step geometry.
const top = Math.max(...cloud.nodes.map(node => node.position[1]));
const gap = -1.5 - radius - top - cloud.contact.radius;
const expected = Math.ceil(gap / (speed * dt)) + 1;
let impulse = 0, broken = 0, first, maxError = 0;
console.log("time_s,striker_y_m,striker_vy_m_s,broken_bonds,impulse_Ns,elastic_J,total_J");
for (let i = 1; i <= 640; ++i) {
    broken += model.step(dt);
    for (const hit of model.impacts()) {
        if (hit.b !== cloud.nodes.length + 1) continue;
        first ??= i;
        impulse += hit.impulse[1];
    }
    if (i % 8 !== 0) continue;
    const ball = model.obstacles()[1];
    const { elastic, total } = model.energy();
    maxError = Math.max(maxError, Math.abs(mass * (ball.velocity[1] + speed + gravity * i * dt) - impulse));
    console.log([i * dt, ball.position[1], ball.velocity[1], broken, impulse, elastic, total].join(","));
}
const state = model.state();
const blockMomentum = state.nodes.reduce((sum, n, i) =>
    sum + 1000 * cloud.nodes[i].volume * (n.velocity[1] + gravity * state.time), 0);
console.error(JSON.stringify({ first, expected, broken, impulse, blockMomentum, maxError }));
if (!(first === expected && impulse > 0 && maxError < 1e-5 && Math.abs(impulse + blockMomentum) < 1e-5
    && broken > 0 && broken === state.bonds.filter(b => b.broken).length)) {
    throw new Error("Unexpected contact timing, fracture count or momentum transfer");
}
