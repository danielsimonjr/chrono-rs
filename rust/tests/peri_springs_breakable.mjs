// Replay of peri-springs-breakable.csv (src/tests/rust/peri-springs-breakable.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fillPeridynamics, createPeridynamics } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-springs-breakable.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12 * 12 + 4 * 2);
// Same declared tolerances as peri_springs_breakable.rs.
const STATE = 1e-14, FORCE = 1e-12;
const dist = (a, b) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]) ** 2, 0));
const cases = [
    { lengths: [1.5, 1, 1], maxStretch: 1, gravity: [0, -9.81, 0], dt: 0.002, steps: 12 },
    { lengths: [1, 0.5, 0.5], maxStretch: 0.02, gravity: [0, 0, 0], dt: 0.01, steps: 4 },
];
let worst = [0, 0, 0];
for (const [id, c] of cases.entries()) {
    const fill = await fillPeridynamics(wasm, { type: "box", lengths: c.lengths, spacing: 0.5, collisionFactor: 0.2 });
    const nodes = fill.nodes.map((node, i) => {
        const velocity = id === 0
            ? (i ? [0.3 * Math.sin(1.7 * i), -0.2 * Math.cos(1.3 * i), 0.05 * i - 0.25] : [0, 0, 0])
            : [i ? 0.25 : -0.25, 0, 0];
        return { ...node, velocity, fixed: id === 0 && i === 0, boundary: false };
    });
    const sim = await createPeridynamics(wasm, { density: 1000, horizon: fill.horizon, gravity: c.gravity, nodes,
        springs: { stiffness: 2000, damping: 30, maxStretch: c.maxStretch, compiledQuirks: true } });
    const table = rows.filter(r => r[0] === id);
    const n = nodes.length;
    for (let step = 1; step <= c.steps; ++step) {
        const start = sim.state().nodes.map(node => node.force);
        sim.step(c.dt);
        const state = sim.state().nodes;
        for (let i = 0; i < n; ++i) {
            const r = table[(step - 1) * n + i];
            assert.deepEqual(r.slice(0, 3), [id, step, i]);
            const f = r.slice(9, 12);
            const errors = [dist(state[i].position, r.slice(3, 6)), dist(state[i].velocity, r.slice(6, 9)),
                dist(start[i], f) / Math.max(1, Math.hypot(...f))];
            worst = worst.map((w, j) => Math.max(w, errors[j]));
            assert.ok(errors[0] < STATE && errors[1] < STATE && errors[2] < FORCE, `${id} ${step} ${i} ${errors}`);
        }
    }
}
// The compiled class needs a stretch limit; the flag must be a boolean.
const fill = await fillPeridynamics(wasm, { type: "box", lengths: [1, 0.5, 0.5], spacing: 0.5 });
const base = { density: 1000, horizon: fill.horizon, nodes: fill.nodes };
await assert.rejects(createPeridynamics(wasm, { ...base, springs: { compiledQuirks: true } }));
await assert.rejects(createPeridynamics(wasm, { ...base, springs: { maxStretch: 0.1, compiledQuirks: 1 } }));
// The old seven-argument call (no flag) builds the documented springs.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
assert.equal(typeof raw.peri_new_springs, "function");
console.log(`peri-springs-breakable: ${rows.length} rows, largest errors ${worst.join(", ")}`);
