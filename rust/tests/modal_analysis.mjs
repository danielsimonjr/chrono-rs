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
console.log("modal analysis: spans, matrices and solves pass");
