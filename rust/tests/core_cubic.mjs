// Replay all nine ChCubicSpline endpoint combinations on two knot sets.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCubicSpline } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-cubic.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const sides = value => [undefined, { type: "first", value }, { type: "second", value }];
let index = 0;
for (const [t, y] of [
    [[-1, 2], [3, -1]],
    [[-2, -0.75, 0, 0.25, 2.5], [1, -3, 0.125, 4, 2]],
]) {
    for (const [l, left] of sides(1.25).entries()) {
        for (const [r, right] of sides(-2.5).entries()) {
            const spline = await createCubicSpline(module, t, y, { left, right });
            for (let i = 0; i < 2 * t.length - 1; i++) {
                const row = rows[index++];
                assert.deepEqual(row.slice(0, 3), [t.length, l, r]);
                const { value, first, second } = spline.evaluate(row[5]);
                [value, first, second].forEach((v, j) => {
                    assert.ok(Math.abs(v - row[6 + j]) < 1e-12, `row ${index} component ${j}`);
                });
            }
        }
    }
}
assert.equal(index, rows.length);

const t = new Float64Array([0, 0.5, 2]), y = [0, 0.125, 8];
const options = { left: { type: "second", value: 0 }, right: { type: "second", value: 12 } };
const chrono = await createCubicSpline(module, t, y, options);
const cubic = await createCubicSpline(module, t, y, { ...options, independent: true });
assert.ok(Math.abs(chrono.evaluate(2).second) < 1e-12);
assert.deepEqual(cubic.evaluate(1), { value: 1, first: 3, second: 6 });
for (const x of [-1, 2.01, NaN, Infinity, "1"]) assert.throws(() => cubic.evaluate(x), RangeError);
for (const invalid of [null, { independent: 1 }, { typo: true }, { left: {} },
    { right: { type: "second", value: NaN } }, { left: { type: "default", value: 1 } }]) {
    await assert.rejects(createCubicSpline(module, t, y, invalid), RangeError);
}
for (const invalid of [[1], [0, 0, 2], [0, 2, 1], [0, NaN, 1], [0, 1, 2, 3]]) {
    await assert.rejects(createCubicSpline(module, invalid, y), RangeError);
}
const large = new Float64Array(100001);
await assert.rejects(createCubicSpline(module, large, large), RangeError);

// Invalid raw replacements leave the prior curve available.
const wasm = (await WebAssembly.instantiate(module)).exports;
assert.equal(wasm.cubic_spline_evaluate(1), 0);
const address = wasm.mesh_values(4);
new Float64Array(wasm.memory.buffer, address, 4).set([0, 2, 1, 5]);
assert.equal(wasm.cubic_spline_new(2, 0, 0, 0, 0, 0), 1);
for (const args of [[3, 0, 0, 0, 0, 0], [2, 3, 0, 0, 0, 0], [2, 0, 0, 0, 0, 2]]) {
    assert.equal(wasm.cubic_spline_new(...args), 0);
}
assert.equal(wasm.cubic_spline_evaluate(1), 3);
assert.deepEqual([...new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 3)], [3, 2, 0]);
