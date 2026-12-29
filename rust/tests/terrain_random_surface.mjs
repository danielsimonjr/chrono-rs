// Replays terrain-random-surface.csv (RandomSurfaceTerrain.cpp) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRandomSurfaceTerrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("terrain-random-surface.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 13083);
// Same declaration and reason as terrain_random_surface.rs: LU against
// local bilinear interpolation, amplified by the 5 cm normal chords.
const TOL = 1e-11;

const LENGTHS = [300, 120, 75.5, 40, 8.6, 12, 31.25], WIDTHS = [5, 3.3, 0.3, 7.9, 4];
const HEIGHTS = [0, 0.25, -1.5], FRICTIONS = [0.8, 0.55, 1.1], TRACKS = [2, 1.6, 2.4];
const UNEVEN = [0.5e-6, 1e-6, 2e-6, 3e-6, 1e-5, 5e-5, 2e-4, 1e-3, 4e-3, 9e-3, 2e-2], WAVY = [2, 1.5, 2.5, 3];

async function build(c) {
    const make = (length, width, height = 0, friction = 0.8, compiledQuirks = false) =>
        createRandomSurfaceTerrain(module, { length, width, height, friction, compiledQuirks });
    if (c <= 18) {
        const t = await make(LENGTHS[c % 7], WIDTHS[c % 5], HEIGHTS[c % 3], FRICTIONS[c % 3]);
        t.initialize({ preset: c, trackWidth: TRACKS[c % 3] });
        return t;
    }
    if (c <= 29) {
        const i = c - 19;
        const t = await make(LENGTHS[(i + 2) % 7], WIDTHS[(i + 1) % 5], HEIGHTS[i % 3]);
        t.initialize({ unevenness: UNEVEN[i], waviness: WAVY[i % 4], trackWidth: TRACKS[i % 3], correlation: false });
        return t;
    }
    if (c === 30) {
        const t = await make(60, 4, 0.1);
        t.initialize({ iri: 3, trackWidth: 1.8, correlation: false });
        return t;
    }
    if (c === 31) {
        const t = await make(45, 3);
        t.initialize({ unevenness: 1e-3, trackWidth: 2, correlation: true });
        return t;
    }
    if (c === 32) {
        const t = await make(50, 5, 0.2, 0.8, true);
        t.initialize({ unevenness: 7e-6, waviness: 2.2, trackWidth: 2, correlation: false });
        t.initialize({ unevenness: 3e-6, waviness: 1.8, trackWidth: 1.7, correlation: true });
        return t;
    }
    if (c >= 34 && c <= 38) {
        const i = c - 34, limit = [2e-6, 8e-6, 32e-6, 128e-6, 512e-6][i], waviness = 2 + 0.1 * i;
        const t = await make(30 + 7 * i, 4, 0.05 * i, 0.8, true);
        t.initialize({ unevenness: limit, waviness, trackWidth: TRACKS[i % 3], correlation: false });
        t.initialize({ unevenness: limit, waviness, trackWidth: TRACKS[(i + 1) % 3], correlation: true });
        return t;
    }
    if (c === 39) {
        const t = await make(55, 4, 0, 0.8, true);
        t.initialize({ unevenness: 4e-6, waviness: 2.3, trackWidth: 1.9, correlation: false });
        t.initialize({ iri: 2.5, trackWidth: 1.9, correlation: true });
        return t;
    }
    if (c >= 40 && c <= 44) {
        // Fresh correlated calls, classes A (lower clamp) to E: the documented behaviour.
        const i = c - 40;
        const t = await make(33.2, 2.6, -0.4, 0.6);
        t.initialize({ unevenness: [0.5e-6, 3e-6, 2e-5, 1e-4, 4e-4][i], waviness: 2.5,
            trackWidth: TRACKS[(i + 2) % 3], correlation: true });
        return t;
    }
    if (c === 45 || c === 46) {
        const t = await make(27.9, 0.3, 1.5, 0.9);
        t.initialize({ iri: [6, 30][c - 45], trackWidth: 2.2, correlation: true });
        return t;
    }
    const t = await make(40, 4, 0, 0.8, true);
    t.initialize({ preset: "ISO8608_C_NOCORR", trackWidth: 2 });
    t.initialize({ preset: "ISO8608_B_CORR", trackWidth: 1.5 });
    return t;
}

let worst = 0, count = 0;
const near = (a, e, what) => {
    const err = Math.abs((a ?? -1) - e);
    assert.ok(err <= TOL, `${what}: ${a} vs ${e}`);
    worst = Math.max(worst, err);
    count++;
};
for (let c = 0; c < 47; c++) {
    const t = await build(c);
    t.setCompiledQuirks(true);  // the table holds the compiled mesh and curves
    const mesh = t.mesh(), curves = t.curves(), s = t.summary();
    // Forward lateral chords at the start of either flat strip are level (#364).
    for (let i = 0; i < mesh.normals.length; i += 7) {
        for (const j of [1, 4]) assert.ok(mesh.normals[i + j][1] === 0, `case ${c}, vertex ${i + j}`);
    }
    for (const r of rows.filter(r => r[0] === c)) {
        const what = `case ${c} kind ${r[1]} index ${r[2]}`;
        if (r[1] === 0) {
            assert.deepEqual([s.lines, s.fftSize, s.nodes, s.friction], [r[2], r[5], r[6], r[7]], what);
            near(s.rms, r[3], what);
            near(s.iri, r[4], what);
        } else if (r[1] === 1) {
            const { height, normal } = t.query(r[3], r[4]);
            [height, ...normal].forEach((v, k) => near(v, r[5 + k], what));
        } else if (r[1] === 2 && r[2] < 0) {
            const f = mesh.faces;
            assert.deepEqual([mesh.vertices.length, f.length, ...f.at(-1), f[f.length >> 1][0]], r.slice(3), what);
        } else if (r[1] === 2) {
            [...mesh.vertices[r[2]], ...mesh.normals[r[2]]].forEach((v, k) => near(v, r[3 + k], what));
        } else {
            curves[r[2]].flat().forEach((v, k) => near(v, r[3 + k], what));
        }
    }
}
console.log(`${count} values, largest error ${worst}`);

// Rejections leave no terrain or keep the previous surface.
await assert.rejects(createRandomSurfaceTerrain(module, { length: 0.5 }), RangeError);
// Synthesis grows as the square of the length: lanes stop at 1000 m.
await assert.rejects(createRandomSurfaceTerrain(module, { length: 1001 }), RangeError);
await assert.rejects(createRandomSurfaceTerrain(module, { length: 1e6 }), RangeError);
await assert.rejects(createRandomSurfaceTerrain(module, { width: -1 }), RangeError);
await assert.rejects(createRandomSurfaceTerrain(module, { colour: 1 }), RangeError);
const t = await createRandomSurfaceTerrain(module, { length: 30, width: 4 });
assert.throws(() => t.query(1, 0), RangeError);
assert.throws(() => t.initialize({ preset: "ISO8608_Z" }), RangeError);
assert.throws(() => t.initialize({ unevenness: NaN }), RangeError);
t.initialize({ iri: 2.21 * Math.sqrt(5), correlation: false });
const before = t.query(12.3, -0.7);
assert.throws(() => t.initialize({ preset: 3, trackWidth: 0 }), RangeError);
// A waviness of 1000 overflows the spectrum: the C++ class returns NaN heights.
assert.throws(() => t.initialize({ unevenness: 2e-5, waviness: 1000, correlation: false }), RangeError);
assert.throws(() => t.initialize({ unevenness: 2e-5, waviness: -1000, correlation: true }), RangeError);
assert.deepEqual(t.query(12.3, -0.7), before);
// The default mesh carries the height offset.
const lifted = await createRandomSurfaceTerrain(module, { length: 20, height: 0.5 });
lifted.initialize({ unevenness: 1e-4, correlation: false });
const v = lifted.mesh().vertices[300];
assert.ok(Math.abs(lifted.query(v[0], v[1]).height - v[2]) < 1e-14);
assert.equal(lifted.curves().length, 201);
const quirky = await createRandomSurfaceTerrain(module, { length: 30, compiledQuirks: true });
assert.throws(() => quirky.initialize({ unevenness: 3e-6, correlation: true }), RangeError);
