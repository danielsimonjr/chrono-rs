// Replay of peri-materials.csv (src/tests/rust/peri-materials.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamics, createPeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-materials.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const STEPS = 12, DT = 0.002;
assert.equal(rows.length, 5 * STEPS * 12);
// Same declared tolerances as peri_materials.rs.
const STATE = 1e-12, FORCE = 1e-11;
const fill = await fillPeridynamics(wasm, { type: "box", lengths: [1.5, 1, 1], spacing: 0.5, collisionFactor: 0.2 });
const base = { density: 1000, horizon: fill.horizon, gravity: [0, -9.81, 0] };
const cases = [
    { ...base, springs: { stiffness: 2000, damping: 30 } },
    { ...base, young: 2e4, linearElastic: { poisson: 0.3 } },
    { ...base, young: 2e4, linearElastic: { poisson: 0.5 * (2e4 / 9e3) - 1 } },
    { ...base, young: 3e3, damping: 0.01, maxStretch: 1e30 },
    { ...base, liquid: { viscosity: 0.5, pressureStiffness: 40, compiledQuirks: true } },
];
const dist = (a, b) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]) ** 2, 0));
let worst = [0, 0, 0];
for (const [id, options] of cases.entries()) {
    const table = rows.slice(id * STEPS * 12, (id + 1) * STEPS * 12);
    // The compiled liquid orders bond endpoints by node address (last column).
    const order = id === 4 ? table.slice(0, 12).map(r => r[13]) : [...Array(12).keys()];
    const nodes = new Array(12);
    fill.nodes.forEach((node, i) => {
        const s = i;
        const velocity = i ? [0.3 * Math.sin(1.7 * s), -0.2 * Math.cos(1.3 * s), 0.05 * s - 0.25] : [0, 0, 0];
        nodes[order[i]] = { ...node, velocity, fixed: i === 0, boundary: false };
    });
    const sim = await createPeridynamics(wasm, { ...options, nodes });
    for (let step = 1; step <= STEPS; ++step) {
        const start = sim.state().nodes.map(n => n.force);
        const volumes = id === 4 ? sim.liquidState().map(l => l.volume) : null;
        sim.step(DT);
        const state = sim.state().nodes;
        for (let i = 0; i < 12; ++i) {
            const r = table[(step - 1) * 12 + i], k = order[i];
            assert.deepEqual(r.slice(0, 3), [id, step, i]);
            const f = r.slice(9, 12);
            const errors = [dist(state[k].position, r.slice(3, 6)), dist(state[k].velocity, r.slice(6, 9)),
                dist(start[k], f) / Math.max(1, Math.sqrt(f.reduce((s, x) => s + x * x, 0)))];
            worst = worst.map((w, j) => Math.max(w, errors[j]));
            assert.ok(errors[2] < FORCE && errors[0] < STATE && errors[1] < STATE, `${id} ${step} ${i} ${errors}`);
            if (volumes) assert.ok(Math.abs(volumes[k] - r[12]) < 1e-12 * r[12]);
        }
    }
}
await assert.rejects(createPeridynamics(wasm, { ...base, nodes: fill.nodes, liquid: { compiledQuirks: 1 } }));
console.log(`peri-materials: ${rows.length} rows, largest errors ${worst.join(", ")}`);
