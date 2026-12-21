// Chrono ADMM step adjustment on one or two contacts with coupled inertia.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveAdmmContacts } from "../web/chrono.mjs";
import { replay } from "./common/admm.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-steps.csv", import.meta.url), "utf8");
await replay(source, csv, "steps");

const rows = [0, 1, 2].map(i => ({ jacobian: [[i, 1]], unilateral: i === 0 }));
const options = { maxIterations: 4, sigma: 0, friction: [.5] };
const solve = extra => solveAdmmContacts(source, [1, 1, 1], [1, 0, 0], rows, { ...options, ...extra });
for (const [each, threshold, divisor] of [
    [1, 1.5, 1.1 * 1.2 * 1.4 * 1.8],
    [3, 1.5, 1.1 * 1.2 * 1.2 * 1.2],
    [1, 2, 1.1 ** 4],
]) {
    const result = await solve({ stepAdjustment: { policy: "balanced-unscaled", each, threshold, maxFactor: 2 } });
    assert.equal(result.iterations, 4);
    assert.equal(result.dual, 0);
    assert.ok(Math.abs(result.lambda[0] + 1 / divisor) < 1e-14);
}
assert.deepEqual(await solve({ stepAdjustment: { policy: "none" } }), await solve({ adaptive: false }));
assert.deepEqual(await solve({ stepAdjustment: {} }), await solve({ adaptive: true }));
for (const stepAdjustment of [null, true, { policy: "unknown" }, { each: 0 }, { each: 1.1 },
    { each: 2 ** 31 }, { threshold: .99 }, { threshold: NaN }, { maxFactor: Infinity }, { maxFactor: .5 },
    { unknown: true }]) {
    await assert.rejects(solve({ stepAdjustment }), RangeError);
}
await assert.rejects(solve({ stepAdjustment: {}, adaptive: true }), RangeError);
await assert.rejects(solve({ stepAdjustment: { policy: "balanced-range" }, primalTolerance: 0 }), RangeError);
await assert.rejects(solve({ stepAdjustment: { policy: "balanced-range" }, dualTolerance: 0 }), RangeError);

// Validate the raw ABI independently of the JavaScript guardrails.
const { exports: wasm } = await WebAssembly.instantiate(source);
const offset = wasm.input_buffer(16);
const input = new DataView(wasm.memory.buffer, offset, 16);
input.setFloat64(0, 1, true);
input.setFloat64(8, 3, true);
const run = (policy, each) => wasm.solve_admm_adjusted(1, 0, 0, 0, 1, 1e-6, 1e-6, .1, 0,
    policy, .1, 0, 0, 0, 0, each, 1.5, 50);
assert.equal(run(2, 5), 5);
assert.equal(run(1, 0), -1);
assert.equal(run(4, 5), -1);
assert.equal(run(2, 0xffffffff), -1);
