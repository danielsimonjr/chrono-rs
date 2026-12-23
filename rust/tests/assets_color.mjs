// ChColor and ChColormap through Wasm, against src/tests/rust/assets-color.sh,
// to the bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { colormapTypes, createColor } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const c = await createColor(module);
const rows = (await readFile(new URL("assets-color.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const counts = Array(7).fill(0);
for (const v of rows) {
    counts[v[0]]++;
    const rgb = i => v.slice(i, i + 3);
    if (v[0] === 0) assert.deepEqual(c.default, rgb(1));
    if (v[0] === 1) assert.deepEqual(c.rgb2hsv(rgb(1)), rgb(4), `${v}`);
    if (v[0] === 2) assert.deepEqual(c.hsv2rgb(rgb(1)), rgb(4), `${v}`);
    if (v[0] === 3) {
        assert.deepEqual(c.interp(rgb(1), rgb(4), v[7], { compiled: true }), rgb(8), `${v}`);
        const f = Math.min(1, Math.max(0, v[7]));
        assert.deepEqual(c.interp(rgb(1), rgb(4), v[7]), c.interp(rgb(1), rgb(4), f, { compiled: true }));
    }
    if (v[0] === 4) assert.deepEqual(c.mix(rgb(1), rgb(4)), rgb(7), `${v}`);
    if (v[0] === 5) {
        const name = colormapTypes[v[1]];
        assert.deepEqual(c.colormap(name, v[2], 0, 1, { compiled: true }), rgb(5), `${v}`);
        assert.deepEqual(c.colormap(name, v[2], v[3], v[4], { compiled: true }), rgb(8), `${v}`);
    }
    if (v[0] === 6) {
        const name = colormapTypes[v[1]];
        const text = [c.typeAsString(name), c.dataFilename(name), c.imageFilename(name)][v[2]];
        assert.deepEqual([...new TextEncoder().encode(text)], v.slice(3));
    }
}
assert.deepEqual(counts, [1, 14, 14, 6, 7, 132, 36]);
// The full blue table keeps its entry at 0.
assert.deepEqual(c.colormap("BLUE", 0).map(Math.fround), [0.039216, 0.113725, 0.184314].map(Math.fround));
assert.throws(() => c.colormap("TURBO", 0), RangeError);
assert.throws(() => c.mix([1, 1], [0, 0, 0]), RangeError);
assert.throws(() => c.interp([1, 1, 1], [0, 0, 0], "0.5"), RangeError);
console.log(`assets_color: ${rows.length} rows, largest error 0`);
