// ChConstants and the helpers of ChUtils.h through Wasm, against
// src/tests/rust/core-utils.sh, to the bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMathUtils, mathConstantNames } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const u = await createMathUtils(module);
const rows = (await readFile(new URL("core-utils.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const inputs = ["Chrono Engine 9.0_x", "MiXeD-case [a-z] {A-Z} été", "12345 !@#$% `~"];
let cases = 0;
let lines = 0;
let pairs = 0;
for (const v of rows) {
    if (v[0] === 0) assert.deepEqual(mathConstantNames.map(n => u.constants[n]), v.slice(1));
    if (v[0] === 1) {
        assert(Object.is(u.wrapAngle(v[1]), v[2]), `${v}`);
        assert(Object.is(u.wrapAngle(v[1], false), v[3]), `${v}`);
    }
    if (v[0] === 2) assert(Object.is(u.clamp(v[1], v[2], v[3]), v[4]), `${v}`);
    if (v[0] === 3) assert.equal(u.signum(v[1]), v[2]);
    if (v[0] === 5) {
        const r = u.pointLineDistance(v.slice(1, 4), v.slice(4, 7), v.slice(7, 10));
        assert(Object.is(r.dist, v[10]) && Object.is(r.u, v[11]) && r.inSegment === (v[12] === 1), `${v}`);
        lines++;
    }
    if (v[0] === 6) {
        const r = u.closestLinesPoints(v.slice(1, 4), v.slice(4, 7), v.slice(7, 10), v.slice(10, 13));
        if (v[13] === 0) assert.equal(r, null, `${v}`);
        else assert.deepEqual([...r.pa, ...r.pb, r.ua, r.ub], v.slice(14, 22), `${v}`);
        pairs++;
    }
    if (v[0] === 4) {
        const text = inputs[cases++ >> 1];
        const out = v[1] === 0 ? u.toUpper(text) : u.toLower(text);
        assert.deepEqual([...new TextEncoder().encode(out)], v.slice(2));
    }
}
assert.equal(cases, 6);
assert.equal(lines, 8);
assert.equal(pairs, 11);
assert.throws(() => u.closestLinesPoints([0, 0, 0], [1, 0, 0], [0, 1, 0]), RangeError);
assert.equal(u.pointLineDistance([0.3, 0.7, 0.1], [1, 1, 1], [1, 1, 1]).u, -Infinity);
assert.throws(() => u.pointLineDistance([0, 0], [0, 0, 0], [1, 0, 0]), RangeError);
assert(Number.isNaN(u.clamp(NaN, 0, 1)));
assert.equal(u.signum(NaN), 0);
assert.equal(u.toUpper(""), "");
assert.throws(() => u.clamp("1", 0, 1), RangeError);
// Largest accepted text and one byte more.
const big = "a".repeat(1 << 20);
assert.equal(u.toUpper(big), "A".repeat(1 << 20));
assert.throws(() => u.toUpper(big + "a"), RangeError);
assert.ok(u.memoryBytes() < 96 * 1024 * 1024, `${u.memoryBytes()}`);
console.log(`core_utils: ${rows.length} rows, largest error 0`);
