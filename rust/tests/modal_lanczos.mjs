import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";
import { replayUndamped } from "./common/modal.mjs";

// Same file and declared tolerances as modal_lanczos.rs, see replayUndamped.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const modal = await createModalEigen(module);
const lines = (await readFile(new URL("modal-lanczos.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 17);
const worst = replayUndamped(lines, (system, options) => modal.lanczosModes(system, options), assert);
console.log(`worst eigenvalue difference ${worst.worstValue.toExponential(3)} of its bound, worst subspace difference ${worst.worstVector.toExponential(3)} of its bound`);
const one = { size: 2, mass: [[0, 0, 1], [1, 1, 1]], stiffness: [[0, 0, 2], [0, 1, -1], [1, 0, -1], [1, 1, 2]] };
assert.equal(modal.lanczosModes(one, { requests: [[1, 1]], positionsOnly: true }).eigenvalues.length, 1);
assert.throws(() => modal.lanczosModes(one, { requests: [[1, NaN]] }), RangeError);
assert.throws(() => modal.lanczosModes(one, { requests: [[1, 1]], tolerance: 0 }), RangeError);
assert.throws(() => modal.lanczosModes({ size: 2, mass: [[0, 0, 1]], stiffness: [[0, 0, 1]] }, { requests: [[1, 1]] }), RangeError);
