// Replay of peri-bb-implicit.csv (src/tests/rust/peri-bb-implicit.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamics, createPeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-bb-implicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12 * 12 + 4 * 12);
// Same declared tolerances as peri_bb_implicit.rs.
const POSITION = 1e-15, VELOCITY = 1e-14;
const dist = (a, b) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]) ** 2, 0));
const fill = await fillPeridynamics(wasm, { type: "box", lengths: [1.5, 1, 1], spacing: 0.5, collisionFactor: 0.2 });
const nodes = fill.nodes.map((node, i) => ({ ...node, fixed: i === 0, boundary: false,
    velocity: i ? [0.3 * Math.sin(1.7 * i), -0.2 * Math.cos(1.3 * i), 0.05 * i - 0.25] : [0, 0, 0] }));
let worst = [0, 0];
for (const [id, fracture, brk, steps] of [[0, 1e30, 1e30, 12], [1, 0.002, 0.004, 4]]) {
    const sim = await createPeridynamics(wasm, { nodes, young: 3e3, density: 1000, horizon: fill.horizon,
        damping: 0.01, maxStretch: fracture, gravity: [0, -9.81, 0],
        implicit: { breakStretch: brk, tolerance: 1e-14, maxIterations: 100000 } });
    const table = rows.filter(r => r[0] === id);
    for (let step = 1; step <= steps; ++step) {
        sim.step(0.002);
        const state = sim.state().nodes;
        for (let i = 0; i < 12; ++i) {
            const r = table[(step - 1) * 12 + i];
            assert.deepEqual(r.slice(0, 3), [id, step, i]);
            const errors = [dist(state[i].position, r.slice(3, 6)), dist(state[i].velocity, r.slice(6, 9))];
            worst = worst.map((w, j) => Math.max(w, errors[j]));
            assert.ok(errors[0] < POSITION && errors[1] < VELOCITY, `${id} ${step} ${i} ${errors}`);
        }
    }
}
console.log(`peri-bb-implicit: ${rows.length} rows, largest errors ${worst.join(", ")}`);
