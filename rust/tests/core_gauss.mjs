import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { gaussPoints } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-gauss.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 131);
let i = 0;
for (const [kind, domain, counts] of [
    [0, "triangle", [1]], [1, "square", [1, 4, 9, 16]], [2, "cube", [1, 8, 27, 64]],
]) {
    for (const count of counts) {
        const points = await gaussPoints(source, domain, count);
        assert.equal(points.length, count);
        for (const { number, coordinates, weight } of points) {
            assert.deepEqual([kind, count, number, ...coordinates, weight], rows[i++]);
        }
    }
}
assert.equal(i, rows.length);
for (const [domain, count] of [["line", 65], ["triangle", 3], ["square", 8], ["cube", 0],
    ["cube", 8.25], ["cube", 2 ** 32 + 8]]) {
    await assert.rejects(gaussPoints(source, domain, count), RangeError);
}
