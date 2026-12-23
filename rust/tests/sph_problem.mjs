// Run from the repository root after building the Wasm module. Replays sph-problem.csv (the grids of the real
// ChFsiProblemSPH member functions) through buildSphProblem with the tolerance of the native replay: counts, grid
// points, removed particles and boundary conditions exact, positions and boxes within 1e-12 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { buildSphProblem } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const { close, largest } = replay(1e-12);
const cases = new Map();
const at = id => cases.get(id) ?? cases.set(id, { ops: [], shapes: [], bce: [], sph: [], bnd: [] }).get(id);
for (const r of parse(await readFile(new URL("sph-problem.csv", import.meta.url), "utf8"))) {
    const c = at(r[1]), v = r.slice(2);
    switch (r[0]) {
        case 1: c.head = v; break;
        case 2: c.ops.push(v); break;
        case 3: c.levels = v; break;
        case 4: c.shapes.push(v); break;
        case 5: c.bce.push(v); break;
        case 6: c.removed = v[0]; break;
        case 7: c.summary = v; break;
        case 8: c.sph.push(v); break;
        case 9: c.bnd.push(v); break;
    }
}
const BC = ["none", "periodic", "inletOutlet"];
function ops(c) {
    return c.ops.map(o => {
        const a = o.slice(1);
        switch (o[0]) {
            case 0: case 1: return { op: o[0] === 0 ? "box" : "boxContainer", size: a.slice(0, 3), pos: a.slice(3, 6), sides: a[6] };
            case 2: return { op: "heightMap", columns: a[0], levels: c.levels, length: a[2], width: a[3], heightRange: a.slice(4, 6),
                depth: a[6], uniformDepth: a[7] !== 0, pos: a.slice(8, 11), sides: a[11] };
            case 3: case 4: return { op: o[0] === 3 ? "cylinder" : "cylindricalContainer", innerRadius: a[0], outerRadius: a[1],
                height: a[2], pos: a.slice(3, 6), sides: a[6] };
            case 5: return { op: "domain", min: a.slice(0, 3), max: a.slice(3, 6), bc: a.slice(6, 9).map(i => BC[i]) };
            default: return { op: "body", pos: a.slice(0, 3), rot: a.slice(3, 7), bce: c.bce, shapes: c.shapes.map(s => (
                { kind: ["sphere", "box", "cylinder"][s[0]], center: s.slice(1, 4), rot: s.slice(4, 8), radius: s[8], dims: s.slice(8, 11), length: s[9] })) };
        }
    });
}
const spec = c => ({ grid: c.head[0] === 0 ? "cartesian" : "cylindrical", spacing: c.head[1], layers: c.head[2], compiledQuirks: true, ops: ops(c) });
let checked = 0;
for (const [id, c] of cases) {
    if (c.ops.length === 0) continue;
    const r = await buildSphProblem(module, spec(c));
    const s = c.summary;
    assert.deepEqual([r.sph.length, r.bce.length], [s[0], s[1]], `case ${id} counts`);
    assert.deepEqual(r.removed, c.removed === undefined ? [] : [c.removed], `case ${id} removed`);
    [...r.offsets.sph, ...r.offsets.bce, ...r.sphAabb.min, ...r.sphAabb.max, ...r.aabb.min, ...r.aabb.max, ...r.domain.min, ...r.domain.max]
        .forEach((x, i) => close(x, s[2 + i], `case ${id} summary ${i}`));
    assert.deepEqual(r.bc, s.slice(26, 29).map(i => BC[i]));
    for (const [what, got, want] of [["sph", r.sph, c.sph], ["bce", r.bce, c.bnd]]) {
        assert.equal(got.length, want.length);
        got.forEach((p, i) => {
            assert.deepEqual(p.grid, want[i].slice(0, 3), `case ${id} ${what} ${i}`);
            p.position.forEach((x, k) => close(x, want[i][3 + k], `case ${id} ${what} ${i}`));
        });
    }
    checked++;
}
assert.equal(checked, 16);

// Rejections: an invalid length, a wrong grid, a bad side code, a bad boundary name and a one-pixel image.
const bad = [
    { ops: [{ op: "box", size: [-1, 1, 1], pos: [0, 0, 0] }] },
    { ops: [{ op: "cylinder", innerRadius: 0, outerRadius: 1, height: 1, pos: [0, 0, 0] }] },
    { ops: [{ op: "box", size: [1, 1, 1], pos: [0, 0, 0], sides: -1 }] },
    { ops: [{ op: "heightMap", columns: 1, levels: [0, 1], length: 1, width: 1, heightRange: [0, 1], depth: 1, pos: [0, 0, 0] }] },
    { ops: [] },
];
for (const b of bad) await assert.rejects(buildSphProblem(module, { spacing: 0.1, ...b }));
await assert.rejects(buildSphProblem(module, { spacing: 0.1, ops: [{ op: "domain", min: [0, 0, 0], max: [1, 1, 1], bc: ["open", "none", "none"] }] }));

// The largest accepted problem holds 2^16 grid points; one more row is rejected. One call stays below 96 MiB.
const largestOk = await buildSphProblem(module, { spacing: 1, ops: [{ op: "box", size: [63, 31, 31], pos: [0, 0, 0] }] });
assert.equal(largestOk.sph.length, 65536);
const peak = memory.buffer.byteLength;
assert.ok(peak < 96 * 2 ** 20, `memory ${peak}`);
await assert.rejects(buildSphProblem(module, { spacing: 1, ops: [{ op: "box", size: [64, 31, 31], pos: [0, 0, 0] }] }));
console.log(`sph_problem: ${checked} cases, largest relative error ${largest()}, memory at the largest problem ${peak} bytes`);
