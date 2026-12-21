// ChSolverADMM on an offset spherical joint, with and without sliding contact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveAdmmContacts } from "../web/chrono.mjs";
import { replay } from "./common/admm.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-mixed.csv", import.meta.url), "utf8");
await replay(source, csv, "mixed");

const lock = { jacobian: [[0, 1]], bias: 1, compliance: .25 };
for (const rhoBilaterals of [0, -1, NaN, Infinity]) {
    await assert.rejects(solveAdmmContacts(source, [1], [0], [lock], { rhoBilaterals }), RangeError);
}
for (const invalid of [{ unilateral: true }, { lower: -1 }, { upper: 0 }]) {
    await assert.rejects(solveAdmmContacts(source, [1], [0], [{ ...lock, ...invalid }]), RangeError);
}
const result = await solveAdmmContacts(source, [1], [0], [lock], { rhoBilaterals: .5, sigma: 0,
    maxIterations: 1, adaptive: false });
assert.ok(Math.abs(result.lambda[0] + 1 / 1.75) < 1e-14);
assert.ok(Math.abs(result.dual - .5 / 1.75) < 1e-14);

for (const warmVelocity of [null, [], [NaN], [1, 2]]) {
    await assert.rejects(solveAdmmContacts(source, [1], [0], [lock], { warmVelocity }), RangeError);
}
const restart = await solveAdmmContacts(source, [1], [0.25], [{ ...lock, bias: 0.125, lambda: -2 }], {
    rhoBilaterals: 0.5, sigma: 0, maxIterations: 1, adaptive: false, warmVelocity: [0.75]
});
assert.ok(Math.abs(restart.lambda[0] + 1 / 1.75) < 1e-14);
