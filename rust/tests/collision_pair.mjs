// Replay tests/collision-pair.csv (ChCollisionPair, src/tests/rust/collision-pair.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCollisionPair } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
// Every value is copied or computed with the C++ operations: exact.
const TOL = 0;
const CACHE = [1.5, -2.25, 3.125, 0.1, -0.2, 0.3];
const rows = (await readFile(new URL("collision-pair.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(x => ({inf: Infinity, "-inf": -Infinity})[x] ?? Number(x)));
assert.equal(rows.length, 10);
const pair = await createCollisionPair(module);
const g = x => x < 0 ? null : x;
let worst = 0;
for (const x of rows) {
    const cached = x[14] === 1;
    if (x[0] === 0) pair.reset();
    else if (x[0] === 1) pair.intersection(g(x[1]), g(x[2]));
    else pair.set(g(x[1]), g(x[2]), x.slice(3, 6), x.slice(6, 9), x.slice(9, 12), cached ? CACHE : null);
    const s = pair.state();
    const actual = [x[0], s.geo1 ?? -1, s.geo2 ?? -1, ...s.p1, ...s.p2, ...s.normal, s.normDist,
        Number(s.justIntersection), Number(s.reactionsCache !== null)];
    pair.swapGeometries();
    const t = pair.state();
    actual.push(...t.p1, ...t.p2, ...t.normal, t.normDist);
    actual.push(...(pair.cacheFetchSpeed() ?? [-7, -7, -7]), ...(pair.cacheFetchPosition() ?? [-7, -7, -7]));
    assert.equal(pair.cacheStoreSpeed(10, 20, 30), cached);
    assert.equal(pair.cacheStorePosition(40, 50, 60), cached);
    actual.push(...(pair.state().reactionsCache ?? [0, 0, 0, 0, 0, 0]));
    assert.equal(actual.length, x.length);
    actual.forEach((a, k) => {
        // Equal infinities are exact.
        const err = a === x[k] ? 0 : Math.abs(a - x[k]);
        worst = Math.max(worst, err);
        assert.ok(err <= TOL, `case ${x[0]} column ${k}: ${a} != ${x[k]}`);
    });
}

// Rejections leave the record unchanged.
pair.set(1, 2, [0, 0, 0], [0, 0, 1], [0, 0, 1], CACHE);
const saved = pair.state();
assert.throws(() => pair.set(0, 0, [NaN, 0, 0], [0, 0, 0], [1, 0, 0]));
assert.throws(() => pair.set(0, 0, [0, 0, 0], [1, 0, 0], [1e39, 0, 0]));
assert.throws(() => pair.set(0, 0, [0, 0, 0], [1, 0, 0], [1, 0, 0], [1e39, 0, 0, 0, 0, 0]));
assert.throws(() => pair.set(-2, 0, [0, 0, 0], [1, 0, 0], [1, 0, 0]));
assert.throws(() => pair.set(0.5, 0, [0, 0, 0], [1, 0, 0], [1, 0, 0]));
assert.throws(() => pair.intersection(2 ** 33, 0));
assert.equal(pair.cacheStoreSpeed(NaN, 0, 0), false);
assert.equal(pair.cacheStorePosition(1e39, 0, 0), false);
assert.deepEqual(pair.state(), saved);
// Finite points whose distance overflows a float give an infinite distance.
pair.set(0, 0, [0, 0, 0], [1e300, 0, 0], [1, 0, 0]);
assert.equal(pair.state().normDist, Infinity);
console.log(`collision-pair: ${rows.length} cases, largest error ${worst}`);
