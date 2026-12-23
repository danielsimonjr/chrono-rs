// MeshSphericalDecomposition through Wasm against dem-sphere-decomp.csv, with
// the tolerance of dem_sphere_decomp.rs: every count and coordinate exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { demSphereDecomposition } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const STEPS = 0;
const rows = (await readFile(new URL("dem-sphere-decomp.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const mesh = "v 0 0 0\nv 4 0 0\nv 0 4 0\nv 10 0 0\nv 13 0 0\nv 11.5 2.598076211353316 0\nv 20 0 0\n" +
    "v 26 0 0\nv 21 1 0\nv 30 0 0\nv 38 0 0\nv 34 0.6 0\nv 0 10 1\nv 3 10 4\nv 0 13 2.5\nv 1 1 1\nv 2.5 1.2 1.1\n" +
    "v 1.3 2.9 0.4\nf 1 2 3\nf 4 5 6\nf 7 8 9\nf 13 14 15\nf 16 17 18\n";
const sliver = "v 30 0 0\nv 38 0 0\nv 34 0.6 0\nf 1 2 3\n";
const f = Math.fround;
const cases = [[[1, 1, 1], [0, 0, 0], 0.5], [[1, 1, 1], [0, 0, 0], 0.21], [[2, 0.5, 1.5], [0.3, -1.25, 2], 0.35],
    [[0.1, 0.1, 0.1], [5, 5, 5], 0.02], [[1, 1, 1], [0, 0, 0], 0.5], [[1, 1, 1], [0, 0, 0], 0.2358],
    [[1, 1, 1], [0, 0, 0], 0.2853]].map(([s, o, r]) => [s.map(f), o.map(f), f(r)]);
const bits = new DataView(new ArrayBuffer(4));
const key = x => { bits.setFloat32(0, x); const u = bits.getInt32(0); return u < 0 ? -(u & 0x7fffffff) : u; };
let largest = 0, checked = 0;
for (const [c, [scaling, offset, radius]] of cases.entries()) {
    const points = await demSphereDecomposition(source, c < 4 ? mesh : sliver, { scaling, offset, radius });
    assert.equal(points.length, rows.find(r => r[0] === 0 && r[1] === c)[2], `case ${c}`);
    for (const r of rows.filter(r => r[0] === 1 && r[1] === c)) {
        for (let k = 0; k < 3; k++) {
            const steps = Math.abs(key(points[r[2]][k]) - key(f(r[3 + k])));
            assert.ok(steps <= STEPS, `case ${c} centre ${r[2]} axis ${k}`);
            largest = Math.max(largest, steps);
        }
        checked++;
    }
}
assert.equal(checked, 457);
// The sliver whose rows the C++ never finishes is refused, as bad input.
for (const radius of [0.21, 0.35, 0.02, 0.2357, 0.2854])
    await assert.rejects(demSphereDecomposition(source, sliver, { radius }), RangeError);
await assert.rejects(demSphereDecomposition(source, mesh, { radius: 0 }), RangeError);
await assert.rejects(demSphereDecomposition(source, "v 0 0 0\nf 1 2 3\n", { radius: 1 }), RangeError);
// A tiny radius on a large mesh passes 2^20 centres and is refused within the memory of one call.
{
    const { exports: raw } = await WebAssembly.instantiate(source, {});
    const bytes = new TextEncoder().encode(mesh);
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    assert.equal(raw.dem_sphere_decomposition(0.0005, 1, 1, 1, 0, 0, 0), 0);
    assert.ok(raw.dem_sphere_decomposition(0.5, 1, 1, 1, 0, 0, 0) > 0);
    assert.ok(raw.memory.buffer.byteLength <= 96 << 20, `${raw.memory.buffer.byteLength >> 20} MiB`);
    // The largest accepted mesh, and a larger one, stay within the memory of
    // one call: the centres in f32 while they grow and their f64 copy.
    for (const side of [2890, 4090]) {
        const tri = new TextEncoder().encode(`v 0 0 0\nv ${side} 0 0\nv 0 ${side} 0\nf 1 2 3\n`);
        const p = raw.input_buffer(tri.length) >>> 0;
        new Uint8Array(raw.memory.buffer, p, tri.length).set(tri);
        const size = raw.dem_sphere_decomposition(1, 1, 1, 1, 0, 0, 0);
        assert.equal(size > 0, side === 2890, `side ${side}`);
        assert.ok(raw.memory.buffer.byteLength <= 96 << 20, `side ${side}: ${raw.memory.buffer.byteLength >> 20} MiB`);
    }
}
console.log(`${checked} centres, largest error ${largest} f32 steps`);
