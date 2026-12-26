// ChModalAnalysis through Wasm: analysis (frequency spans, GetNumRequestedModes, the position clipping), the
// matrices that LoadMatrices pastes for a rigid system (systemMatrix), and the Solve of the spans with undampedModes
// and dampedModes, as modal_analysis.rs does; the eigensolvers are replayed against Chrono in modal_krylov.mjs and
// modal_damped.mjs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const one = modal.analysis([[6, 2.5]]);
assert.deepEqual(one, { numRequestedModes: 6, clipPositionCoords: true, scaleConstraints: true, frequencySpans: [[6, 2.5]] });
const many = modal.analysis([[3, 0], [4, 10]], { scaleConstraints: false });
assert.equal(many.numRequestedModes, 7);
assert.throws(() => modal.analysis([]), RangeError);
assert.throws(() => modal.analysis([[1.5, 1]]), RangeError);
assert.throws(() => modal.analysis([[1, NaN]]), RangeError);
// The spans of the analysis drive the solves: the chain M = I, K = [2 -1; -1 2] has lambda = -1 and -3.
const chain = { size: 2, mass: [[0, 0, 1], [1, 1, 1]], stiffness: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
const spans = modal.analysis([[2, 0]]);
const undamped = modal.undampedModes(chain, { requests: spans.frequencySpans, positionsOnly: spans.clipPositionCoords });
assert.deepEqual(undamped.eigenvalues.map(([re]) => Math.round(re * 1e10) / 1e10), [-1, -3]);
const damped = modal.dampedModes(chain, { requests: spans.frequencySpans, positionsOnly: spans.clipPositionCoords });
assert.equal(damped.eigenvalues.length, 2);
// LoadMatrices of a rigid system: the mass blocks, zero K and R with their structure, no constraint row.
const world = await createSystem(module, [0, 0, 0]);
world.addBody({ mass: 2, position: [0, 0, 0] });
world.addBody({ mass: 3, position: [1, 0, 0] });
const [M, K, R, Cq] = ["M", "K", "R", "Cq"].map(name => world.systemMatrix(name));
assert.deepEqual([M.rows, K.rows, R.rows, Cq.rows], [12, 12, 12, 0]);
assert.ok(K.entries.every(([, , v]) => v === 0) && R.entries.every(([, , v]) => v === 0));
assert.deepEqual(M.entries.slice(0, 3).map(([, , v]) => v), [2, 2, 2]);

// The chain of modal-analysis-verbose.sh, for its case `id`.
function verboseChain(id) {
    const n = 6, stiffness = [];
    for (let i = 0; i < n; i++) {
        const k = 100 * (1 + i / 8);
        if (i > 0) stiffness.push([i - 1, i - 1, k], [i, i - 1, -k], [i - 1, i, -k]);
        if (i > 0 || id !== 1) stiffness.push([i, i, k]);
    }
    return {
        size: n, constraints: id === 1 ? 1 : 0, stiffness, damping: stiffness.map(([i, j, k]) => [i, j, 0.004 * k]),
        mass: Array.from({ length: n }, (_, i) => [i, i, 1 + i / 4]), jacobian: id === 1 ? [[0, 1, 1], [0, 4, -1]] : [],
    };
}
// A clock that goes on by 1, 2, 3, ... ms from one reading to the next.
let ticks = 0;
const clock = () => (ticks += 1) * (ticks + 1) / 2;
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-12, `${a} ${b}`);
// The text that the compiled analyses print, character for character, and their timers.
const cases = (await readFile(new URL("modal-analysis-verbose.txt", import.meta.url), "utf8")).split("case: ").slice(1);
assert.equal(cases.length, 5);
cases.forEach((text, id) => {
    const end = text.indexOf("\n") + 1, verbose = text[text.indexOf("\n") - 2] === "1", isDamped = id === 2;
    const requests = isDamped ? [[3, 1]] : [[2, 0.5], [2, 3]];
    const run = modal.solve(verboseChain(id), requests, { damped: isDamped, verbose, clock });
    assert.equal(run.report, text.slice(end), `case ${id}`);
    assert.equal(run.eigenvalues.length, isDamped ? 3 : 4);
    assert.equal(run.times.matrixAssembly, 0);
    assert.ok(run.times.eigenSolver > 0);
    near(run.times.solutionPostProcessing - run.times.eigenSolver, 1e-3);
    // The numbers of the kinds without timers.
    const same = isDamped ? modal.dampedModes(verboseChain(id), { requests, positionsOnly: true })
        : modal.undampedModes(verboseChain(id), { requests, positionsOnly: true });
    assert.deepEqual(run.eigenvalues, same.eigenvalues.map(z => Array.from(z)));
    run.eigenvalues.forEach(([re, im], i) => {
        const w = isDamped ? Math.hypot(re, im) : Math.sqrt(Math.hypot(re, im));
        assert.ok(Math.abs(run.frequencies[i] - w / 2 / Math.PI) <= 1e-14 * w);
    });
    assert.deepEqual(run.vectors.map(v => v.length), run.eigenvalues.map(() => 6));
});
// Solve(assembly) of the world, which comes back as it was; after an error of the clock too.
world.addDistance(0, 1, 1);
const before = JSON.stringify([0, 1].map(i => world.state(i)));
const free = world.modalAnalysis([[3, 0.5]], { verbose: true, clock });
assert.equal(free.frequencies.length, 3);
assert.ok(free.frequencies.every(f => Math.abs(f) < 1e-4));
near(free.times.eigenSolver - free.times.matrixAssembly, 1e-3);
near(free.times.solutionPostProcessing - free.times.eigenSolver, 1e-3);
assert.ok(free.report.startsWith("Search for modes around the frequency 0.5: successful.\n"));
let calls = 0;
assert.throws(() => world.modalAnalysis([[3, 0.5]], { clock: () => { if (++calls === 3) throw new Error("clock"); return 0; } }), /clock/);
for (const [bad, options] of [[[], {}], [[[1.5, 1]], {}], [[[1, NaN]], {}], [[[101, 0]], {}], [[[1, 0]], { tolerance: 0 }],
    [[[1, 0]], { maxIterations: 0 }], [[[1, 0]], { damped: 1 }], [[[1, 0]], { clock: 1 }], [[[1, 0]], { clock: () => NaN }]])
    assert.throws(() => world.modalAnalysis(bad, options), RangeError);
assert.equal(JSON.stringify([0, 1].map(i => world.state(i))), before);
assert.ok(world.modalAnalysis([[1, 1]]).times.eigenSolver >= 0);
console.log("modal analysis: spans, matrices, solves, verbose text and timers pass");
