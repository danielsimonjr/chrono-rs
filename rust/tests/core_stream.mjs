import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { formatMathValue } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const input = await readFile(new URL("core-stream.csv", import.meta.url), "utf8");
const expected = await readFile(new URL("core-stream.txt", import.meta.url), "utf8");
let out = "";
for (const line of input.trim().split("\n")) {
    const [n, x, y, z, ...rotation] = line.split(",").map(Number);
    const position = [x, y, z], raw = [x, y, z, -0];
    for (const [kind, value] of [["vector2", [x, y]], ["vector", position], ["quaternion", raw],
        ["coordsys", { position, rotation: raw }], ["frame", { position, rotation }]]) {
        const text = await formatMathValue(source, kind, value, n);
        out += text + "\n";
        if (n === 6) assert.equal(await formatMathValue(source, kind, value), text);
    }
}
assert.equal(out, expected);
assert.equal(await formatMathValue(source, "vector2", [10, 0], 0), "1e+01  0");
for (const args of [["movingFrame", {}], ["vector", [0, 1]], ["vector2", [0, NaN]],
    ["vector2", [0, 1], 1.5], ["vector2", [0, 1], -1], ["vector2", [0, 1], 1076]]) {
    await assert.rejects(formatMathValue(source, ...args), RangeError);
}
