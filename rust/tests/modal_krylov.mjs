import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";
import { replayUndamped } from "./common/modal.mjs";

// Same file and declared tolerances as modal_krylov.rs, see replayUndamped.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const lines = (await readFile(new URL("modal-krylov.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 17);
const worst = replayUndamped(lines, (system, options) => modal.undampedModes(system, options), assert);
console.log(`worst eigenvalue difference ${worst.worstValue.toExponential(3)} tol, worst subspace difference ${worst.worstVector.toExponential(3)} tol`);
const one = { size: 2, mass: [[0, 0, 1], [1, 1, 1]], stiffness: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
assert.equal(modal.undampedModes(one, { requests: [[1, 1]], positionsOnly: true }).eigenvalues.length, 1);
// Spans are ChFreqSpan in Hz: sqrt(3) / 2 pi Hz finds the upper mode of the chain (lambda = -3), the lower one
// (lambda = -1) at 1 / 2 pi Hz. Tolerance 1e-10.
for (const [w, lambda] of [[1, -1], [Math.sqrt(3), -3]]) {
    for (const solve of [modal.undampedModes, modal.lanczosModes, modal.dampedModes]) {
        const found = solve(one, { spans: [[1, w / (2 * Math.PI)]], positionsOnly: true }).eigenvalues;
        assert.equal(found.length, 1);
        // The damped solver gives i w for an undamped mode, the others lambda = -w^2.
        const value = solve === modal.dampedModes ? -(found[0][1] ** 2) : found[0][0];
        assert.ok(Math.abs(value - lambda) < 1e-10, `${w}: ${found[0]}`);
    }
}
assert.throws(() => modal.undampedModes(one, { requests: [[1, 1]], spans: [[1, 1]] }), RangeError);
assert.throws(() => modal.undampedModes(one, {}), RangeError);
assert.throws(() => modal.undampedModes(one, { spans: [[1, Infinity]] }), RangeError);
assert.throws(() => modal.undampedModes(one, { requests: [[1, NaN]] }), RangeError);
assert.throws(() => modal.undampedModes(one, { requests: [[1, 1]], tolerance: 0 }), RangeError);
assert.throws(() => modal.undampedModes({ size: 2, mass: [[0, 0, 1]], stiffness: [[0, 0, 1]] }, { requests: [[1, 1]] }), RangeError);
