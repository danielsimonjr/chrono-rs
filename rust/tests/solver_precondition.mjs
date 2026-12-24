// ChSolverADMM on one joint and up to two contacts with diagonal preconditioning.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveAdmmContacts } from "../web/chrono.mjs";
import { replay } from "./common/admm.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-precondition.csv", import.meta.url), "utf8");
await replay(source, csv, "precondition");

const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-14, actual + " vs " + expected);
const lock = { jacobian: [[0, 1]], bias: .125, compliance: .25, lambda: -2 };
for (const acceleration of ["basic", "nesterov"]) {
    const options = { acceleration, adaptive: false, precondition: true, rhoBilaterals: .5,
        maxIterations: 1, sigma: .25, warmVelocity: [.75] };
    const result = await solveAdmmContacts(source, [3.75], [.25], [lock], options);
    // The physical dual is -.375. Nesterov shifts z by 4 * dual / .5.
    const z = acceleration === "basic" ? -2 : -5;
    const impulse = (.75 * z / 4) / (4 + .75 / 4);
    const change = .5 * (impulse + 2) / 4;
    near(result.lambda[0], impulse);
    near(result.velocity[0], .25 + 3.75 * impulse);
    near(result.primal, acceleration === "basic" ? 3 : impulse - z);
    near(result.dual, acceleration === "basic" ? .375 - change : change);
}
for (const precondition of [1, "true", null]) {
    await assert.rejects(solveAdmmContacts(source, [1], [1], [lock], { precondition }), RangeError);
}

const rows = [{ jacobian: [[0, 1]], unilateral: true }, { jacobian: [] }, { jacobian: [] }];
const options = { precondition: true, friction: [.4], maxIterations: 1, sigma: 0 };
const result = await solveAdmmContacts(source, [12], [-1], rows, options);
const impulse = 1 / (12 + .1 / 4);
near(result.lambda[0], impulse);
near(result.dual, .1 * impulse / 4);
await assert.rejects(solveAdmmContacts(source, [0], [-1], rows, options), RangeError);
await assert.rejects(solveAdmmContacts(source, [1e200], [-1], rows, options), /numerical overflow/);
