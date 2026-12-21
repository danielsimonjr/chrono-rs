import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {createMatrixBatch} from "../web/chrono.mjs";
const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const batch = await createMatrixBatch(source);
const rows = (await readFile(new URL("thread-team.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const totals = new Map();
for (const [enabled, requested, forced, limit, count, index, start, end, sum, positive] of rows) {
    const state = batch.threadInfo(37, requested, forced || undefined);
    assert.equal(state.numProcs, 1);
    assert.equal(positive, 1);
    const key = [enabled, requested, forced].join("/");
    totals.set(key, (totals.get(key) ?? 0) + sum);
    if (!enabled) {
        assert.deepEqual(state, {numProcs: 1, maxThreads: limit, numThreads: count, threadNum: index, start, end});
    }
}
const squareSum = Array.from({length: 37}, (_, i) => (i+1)**2).reduce((a,b) => a+b);
assert.equal(totals.size, 20);
for (const total of totals.values()) assert.equal(total, squareSum);
assert.equal(batch.threadInfo(0xffffffff).end, 0xffffffff);
assert.throws(() => batch.threadInfo(-1));
assert.throws(() => batch.threadInfo(1, 0));
assert.throws(() => batch.threadInfo(1, 3, 9));
