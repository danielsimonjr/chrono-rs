// Replay of peri-forces.csv (src/tests/rust/peri-forces.sh): the force on every node and the state of every bond of
// each matter over 24 steps with fracture, through the JavaScript wrapper.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-forces.csv", import.meta.url), "utf8");
const frames = new Map();
for (const line of csv.trim().split("\n")) {
    const row = line.split(",").map(Number);
    const key = row.slice(0, 3).join();
    if (!frames.has(key)) frames.set(key, []);
    frames.get(key).push(row.slice(3));
}
// Absolute, in N, m and m/s, as in peri_forces.rs.
const BOUNDS = { force: 2e-11, position: 4e-15, velocity: 1.5e-13 };
const worst = { force: 0, position: 0, velocity: 0 };
const near = (kind, x, y, what) => {
    const error = Math.hypot(...x.map((v, k) => v - y[k]));
    worst[kind] = Math.max(worst[kind], error);
    assert.ok(error <= BOUNDS[kind], `${what} ${kind}: ${x} for ${y}`);
};
const solid = { young: 2e3, damping: 0.002, maxStretch: 0.004 };
const laws = [
    solid,
    { implicit: { ...solid, breakStretch: 0.008, compiledQuirks: true } },
    { springs: { stiffness: 100, damping: 1 } },
    { springs: { stiffness: 100, damping: 1, maxStretch: 0.02, compiledQuirks: true } },
    { linearElastic: { young: 2e3, poisson: 0.3, maxStretch: 0.004 } },
    { liquid: { density: 1, viscosity: 0.01, pressureStiffness: 0.5, compiledQuirks: true } },
];
const steps = 24;
let compared = 0;
for (const [scene, law] of laws.entries()) {
    const rows = (step, kind) => frames.get([scene, step, kind].join()) ?? [];
    const nodes = rows(0, 0).map(([i, ...m]) => ({ position: m.slice(0, 3), velocity: m.slice(3, 6),
        volume: 1 + 0.05 * i, mass: 1 + 0.1 * i, fixed: i === 0 || i === 5 }));
    const sim = await createPeridynamicsComposite(wasm, { nodes, horizon: 1.5, gravity: [0, 0, -9.81],
        parts: [{ ...law, nodes: nodes.map((_, i) => i) }],
        ...(scene === 1 ? { implicit: { tolerance: 1e-15, maxIterations: 20000 } } : {}) });
    let breaking = 0;
    for (let step = 0; step <= steps; ++step) {
        const what = `scene ${scene} step ${step}`;
        const state = sim.state();
        for (const [i, ...motion] of rows(step, 0)) {
            near("position", state.nodes[i].position, motion.slice(0, 3), `${what} node ${i}`);
            near("velocity", state.nodes[i].velocity, motion.slice(3, 6), `${what} node ${i}`);
        }
        // The map drops a bond in the step after its break.
        const map = new Map(rows(step, 2).map(([a, b, s]) => [`${a},${b}`, s]));
        for (const b of state.bonds) {
            const expected = map.get(`${b.a},${b.b}`) ?? 2;
            // Only an implicit matter has bonds that are fractured but not broken.
            assert.equal(b.broken ? 2 : Number(b.fractured ?? 0), expected, `${what} bond ${b.a}-${b.b}`);
        }
        if (step === steps) break;
        for (const [i, boundary, ...force] of rows(step, 1)) {
            assert.equal(state.nodes[i].boundary, boundary === 1, `${what} node ${i}`);
            // The bonds of an implicit matter are constraints.
            if (scene !== 1) near("force", state.nodes[i].force, force, `${what} node ${i}`);
            compared++;
        }
        breaking += sim.step(1 / 256) > 0;
    }
    if ([0, 1, 3, 4].includes(scene)) assert.ok(breaking >= 3 && sim.damage().intact > 0, `scene ${scene}`);
}
assert.equal(compared, laws.length * steps * 18);
const errors = Object.values(worst).map(x => x.toExponential(2)).join(", ");
console.log(`peri_forces: ok, largest errors ${errors} (N, m, m/s)`);
