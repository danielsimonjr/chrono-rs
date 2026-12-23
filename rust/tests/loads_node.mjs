// Replay the ChLoadsNodeXYZ node loads of loads-node.csv through Wasm; see loads_node.rs for the columns.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPointNodeLoads } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("loads-node.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
// Same tolerance as loads_node.rs: 1e-11 relative to max(1 N, |load|).
const TOLERANCE = 1e-11;
const laws = ["constant", "ramp", "sine", "sineStep"];
const loads = await createPointNodeLoads(module);
assert.equal(rows.length, 67);
let worst = 0;
for (const r of rows) {
    const p = r.slice(1, 13), positions = [r.slice(13, 16), r.slice(16, 19)], velocities = [r.slice(19, 22), r.slice(22, 25)];
    if (r[0] === 2 && r[4] === 3 && r[7] < r[5]) {
        // A reversed sine step: C++ jumps from 2 to 3 at x = 0.5; the port rejects it.
        assert.deepEqual(r.slice(26, 28), [-4 * (r[25] <= 0.5 ? 2 : 3), r[25] <= 0.5 ? 2 : 3]);
        assert.throws(() => loads.force(p.slice(0, 3), { type: "sineStep", values: p.slice(4, 8) }, r[25]));
        continue;
    }
    let result;
    if (r[0] === 0) {
        result = loads.spring({ stiffness: p[0], damping: p[1], restLength: p[2] }, positions, velocities);
    } else if (r[0] === 1) {
        const axis = i => ({ type: laws[p[3 * i]], values: [p[3 * i + 1], p[3 * i + 2]] });
        result = loads.bushing({ laws: [axis(0), axis(1), axis(2)], damping: p.slice(9, 12) }, positions, velocities);
    } else {
        result = [loads.force(p.slice(0, 3), { type: laws[p[3]], values: p.slice(4, 8) }, r[25]), [0, 0, 0]];
    }
    for (const [actual, at] of [[result[0], 26], [result[1], 29]]) {
        const expected = r.slice(at, at + 3);
        const norm = Math.sqrt(expected.reduce((s, x) => s + x * x, 0));
        const error = Math.sqrt(actual.reduce((s, x, i) => s + (x - expected[i]) ** 2, 0)) / Math.max(1, norm);
        assert.ok(error <= TOLERANCE, `${r}: ${actual}`);
        worst = Math.max(worst, error);
    }
}
// Rejections: negative stiffness, a sine step in a bushing, a wrong vector, a NaN time.
assert.throws(() => loads.spring({ stiffness: -1 }, [[1, 0, 0], [0, 0, 0]]));
assert.throws(() => loads.bushing({ laws: [{ type: "sineStep", values: [0, 0] }] }, [[1, 0, 0], [0, 0, 0]]));
assert.throws(() => loads.force([1, 2]));
assert.throws(() => loads.force([1, 2, 3], undefined, NaN));
assert.throws(() => loads.force([1, 2, 3], { type: "ramp", values: [1, 2, 3, 4, 5] }));
const wasm = (await WebAssembly.instantiate(module)).exports;
wasm.input_buffer(24 * 8);
assert.equal(wasm.node_load_evaluate(0), 0);
wasm.input_buffer(25 * 8);
assert.equal(wasm.node_load_evaluate(3), 0);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`loads-node: ${rows.length} rows, largest relative error ${worst}`);
