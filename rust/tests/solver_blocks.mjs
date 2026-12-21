// Two moving bodies with off-diagonal inertia on each.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveAdmmBlocks } from "../web/chrono.mjs";
import { replay } from "./common/admm.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-blocks.csv", import.meta.url), "utf8");
await replay(source, csv, false, true);

const blocks = [new Float64Array([2, .5, .5, 1]), [.25]];
const rows = [0, 2, 1].map(i => ({ jacobian: [[i, 1]], lambda: i + 1 }));
const free = [-1, -2, -3];
const saved = structuredClone([blocks, free, rows]);
const out = await solveAdmmBlocks(source, blocks, free, rows,
    { maxIterations: 1, sigma: 0, rhoBilaterals: .5 });
const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-14);
[1 / 7, 4, 9 / 7].forEach((x, i) => near(out.lambda[i], x));
[-1 / 14, -9 / 14, -2].forEach((x, i) => near(out.velocity[i], x));
const empty = await solveAdmmBlocks(source, blocks, free, []);
assert.equal(empty.iterations, 0);
assert.equal(empty.converged, true);
assert.deepEqual([...empty.velocity], free);
for (const bad of [null, [], [[]], [[1]], [[1, 2, 3]], [[1, 1, 0, 1], [1]], [[1, 1, 1, 1], [1]],
    [[1, 2, 2, 1], [1]], [[1, 0, 0, 1], [Infinity]], [new Float64Array(257 * 257)]]) {
    await assert.rejects(solveAdmmBlocks(source, bad, free, rows), RangeError);
}
await assert.rejects(solveAdmmBlocks(source, [blocks[0], [1e200]], free, rows,
    { precondition: true, warmVelocity: free }), /numerical overflow/);
assert.deepEqual([blocks, free, rows], saved);

// Raw Wasm input is untrusted. Reject truncated or malformed block widths
// without replacing the previous successful output on this instance.
const { exports: wasm } = await WebAssembly.instantiate(source);
function run(words) {
    const offset = wasm.input_buffer(8 * words.length);
    const input = new DataView(wasm.memory.buffer, offset, 8 * words.length);
    words.forEach((v, i) => input.setFloat64(8 * i, v, true));
    return wasm.solve_admm_packed(1, 0, 0, 0, 1, 0, 0, .1, 0, 0, .1, 0, 0, 0, words.length - 1);
}
assert.equal(run([1, 2, 3]), 5);
const velocity = () => new DataView(wasm.memory.buffer, wasm.output_buffer(), 40).getFloat64(32, true);
assert.equal(velocity(), 3);
for (const malformed of [[1, 0], [2, 1, 0], [0, 0], [257, 0], [1.5, 1, 0], [1, 1, 1, 1, 0]]) {
    assert.equal(run(malformed), -1);
    assert.equal(velocity(), 3);
}

// Axis 1 receives part of the normal impulse despite having no Jacobian entry.
const contact = [0, 2, 3].map(i => ({ jacobian: [[i, 1]], unilateral: i === 0 }));
const response = await solveAdmmBlocks(source, [blocks[0], [1], [1]], [-1, 0, 0, 0], contact,
    { friction: [.4], maxIterations: 1, sigma: 0, precondition: true });
near(response.lambda[0], 1 / (2 + .1 * 3 / 4));
near(response.velocity[1], .5 * response.lambda[0]);
