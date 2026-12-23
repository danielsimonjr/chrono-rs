// Replay of peri-implicit-break.csv (src/tests/rust/peri-implicit-break.sh): the step in which a bond of
// ChMatterPeriBBimplicit breaks. The compiled C++ keeps the push-only row of the broken bond for that step
// (compiledQuirks); by default the broken bond transmits no force.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPeridynamics, createPeridynamicsComposite } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("peri-implicit-break.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-12;  // absolute, in m and m/s, as in peri_implicit_break.rs
const dt = 0.01;
assert.equal(rows.length, 3);

const create = compiledQuirks => createPeridynamicsComposite(wasm, {
    nodes: [[0, -1], [1, 1]].map(([x, v]) => ({ position: [x, 0, 0], velocity: [v, 0, 0], volume: 1e-3, mass: 1 })),
    horizon: 1.5,
    parts: [
        { nodes: [0, 1], implicit: { young: 1e5, damping: 0, maxStretch: 0.005, breakStretch: 0.01, compiledQuirks } },
        { nodes: [0, 1], springs: { stiffness: 3e4, damping: 0 } },
    ],
    implicit: { tolerance: 1e-15, maxIterations: 10000 },
});
const error = (sim, row) => {
    const { nodes } = sim.state();
    let e = 0;
    nodes.forEach((node, i) => [...node.position, ...node.velocity].forEach((x, k) => {
        e = Math.max(e, Math.abs(x - row[4 + 6 * i + k]));
    }));
    return e;
};

let worst = 0;
const compiled = await create(true);
rows.forEach((row, step) => {
    if (step) compiled.step(dt);
    const e = error(compiled, row);
    worst = Math.max(worst, e);
    assert.ok(e <= TOLERANCE, `step ${step}: ${e}`);
});
assert.ok(compiled.state().bonds[0].broken);

// The default drops the row: step 1 matches, step 2 closes 0.38 m/s faster than the C++.
const plain = await create(false);
plain.step(dt);
assert.ok(error(plain, rows[1]) <= TOLERANCE);
plain.step(dt);
assert.ok(plain.state().nodes[0].velocity[0] - rows[2][7] > 0.3);

// A single implicit matter takes the switch from implicit.compiledQuirks: a load that closes the nodes in the
// breaking step meets the push-only row only with it.
const single = async compiledQuirks => {
    const sim = await createPeridynamics(wasm, {
        nodes: [[0, -1], [1, 1]].map(([x, v]) => ({ position: [x, 0, 0], velocity: [v, 0, 0], volume: 1e-3 })),
        young: 1e5, density: 1000, damping: 0, maxStretch: 0.005, horizon: 1.5,
        implicit: { breakStretch: 0.01, tolerance: 1e-15, maxIterations: 10000, compiledQuirks } });
    sim.step(dt);
    sim.step(dt, [600, 0, 0, -600, 0, 0]);
    return sim.state().nodes[1].velocity[0];
};
assert.ok(await single(true) - await single(false) > 0.1);
await assert.rejects(single(1));

// One switch for the whole system: an implicit part and a breakable spring part must agree.
await assert.rejects(createPeridynamicsComposite(wasm, {
    nodes: [0, 1].map(x => ({ position: [x, 0, 0], volume: 1e-3, mass: 1 })), horizon: 1.5,
    parts: [{ nodes: [0, 1], implicit: { young: 1, compiledQuirks: true } },
        { nodes: [0, 1], springs: { stiffness: 1, maxStretch: 1, compiledQuirks: false } }],
}));
console.log(`peri-implicit-break: 3 rows, largest error ${worst.toExponential(2)}`);
