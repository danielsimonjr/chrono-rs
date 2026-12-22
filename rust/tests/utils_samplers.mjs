// Replay utils-samplers.csv (ChGridSampler, ChHCPSampler) through Wasm, points exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { samplePoints } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("utils-samplers.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(l => l.split(",").map(Number));
let cases = 0;
let points = 0;
for (const input of rows.filter(r => r[0] === 0)) {
    const [, id, sampler, kind, cx, cy, cz, a, b, c, sx, sy, sz] = input;
    const volume = kind === 0 ? { box: [a, b, c] } : kind === 1 ? { sphere: a }
        : { cylinder: a, halfHeight: b, axis: ["x", "y", "z"][kind - 2] };
    const ours = await samplePoints(module, { sampler: sampler ? "hcp" : "grid", center: [cx, cy, cz], volume,
        separation: sampler ? sx : [sx, sy, sz] });
    const expected = rows.filter(r => r[0] === 2 && r[1] === id).map(r => r.slice(3));
    assert.equal(rows.find(r => r[0] === 1 && r[1] === id)[2], expected.length);
    assert.deepEqual(ours, expected, `case ${id}`);
    cases++;
    points += expected.length;
}
assert.equal(cases, 18);
// Rejections: negative size, zero separation, unequal HCP separations, unknown sampler.
for (const bad of [{ volume: { box: [-1, 1, 1] }, separation: 0.1 }, { volume: { sphere: 1 }, separation: 0 },
    { sampler: "hcp", volume: { sphere: 1 }, separation: [0.1, 0.2, 0.1] },
    { sampler: "other", volume: { sphere: 1 }, separation: 0.1 }]) {
    await assert.rejects(() => samplePoints(module, bad));
}
// Sizes: 161³ grid sites reserved 100 MB for the points and 100 MB more for the
// result. The bounds are 2²⁰ sites and 2¹⁶ Poisson cells.
for (const big of [{ volume: { box: [1, 1, 1] }, separation: 1 / 80 },
    { sampler: "hcp", volume: { sphere: 1 }, separation: 0.01 },
    { sampler: "poisson", volume: { box: [1, 1, 1] }, separation: 0.01 }]) {
    await assert.rejects(() => samplePoints(module, big), RangeError);
}
assert.equal((await samplePoints(module, { volume: { box: [1, 1, 1] }, separation: 1 / 49 })).length, 99 ** 3);
console.log(`utils_samplers: ${cases} cases, ${points} points equal to C++`);
