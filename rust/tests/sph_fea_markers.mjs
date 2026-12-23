// Run from the repository root after building the Wasm module. Replays sph-fea-markers.csv (the FEA-marker kernels of
// SphBceManager.cu compiled on the host, src/tests/rust/sph-fea-markers.sh) through createSph().feaMarkers with the
// tolerance of the native replay sph_fea_markers.rs: zero, every value bit for bit (the kernels use only IEEE-exact
// operations), the force map exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";
import { rows as parse } from "./common/sph_replay.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const sph = await createSph(source);
const all = parse(await readFile(new URL("sph-fea-markers.csv", import.meta.url), "utf8"));
const eq3 = (a, e, what) => assert.deepEqual(a, e, what);
let checked = 0;
for (const id of [...new Set(all.map(r => r[1]))]) {
    const mine = all.filter(r => r[1] === id), tag = t => mine.filter(r => r[0] === t);
    const [head] = tag(1);
    const cable = head[2] === 1, nm = head[6], steps = head[7], mass = head[8];
    const elements = tag(2).map(r => r.slice(3));
    let normals = tag(3).map(r => r.slice(3, 6));
    const markers = tag(4).map(r => ({ element: r[3], coords: r.slice(4, 7) }));
    assert.equal(markers.length, nm);
    checked += 1 + elements.length + normals.length + markers.length;
    for (let s = 0; s < steps; s++) {
        const at = t => tag(t).filter(r => r[2] === s);
        const nodes = at(5);
        const pick = k => nodes.map(r => r.slice(4 + k, 7 + k));
        const [pos, vel, acc, exact] = [pick(0), pick(3), pick(6), pick(9)];
        // Case 0 replaces the normal of segment 2 by its direction before step 1, as the generator.
        if (id === 0 && s === 1) {
            const d = [0, 1, 2].map(k => pos[3][k] - pos[2][k]), l = Math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            normals = normals.map((n, e) => (e === 2 ? d.map(x => x * (1 / l)) : n));
        }
        const der = at(12).map(r => r.slice(4, 7));
        const out = sph.feaMarkers({ kind: cable ? "cable" : "shell", nodeDirections: ["none", "average", "exact"][head[3]],
            elements, normals: cable ? normals : [], markers, nodes: { positions: pos, velocities: vel, accelerations: acc, directions: exact },
            derivatives: der, markerMass: mass });
        if (s === 0) {
            assert.deepEqual(out.offsets, tag(10).map(r => r[3]), `case ${id} offsets`);
            assert.deepEqual(out.contributions, tag(11).map(r => r[3]), `case ${id} contributions`);
            checked += tag(10).length + tag(11).length;
        }
        checked += nodes.length + der.length;
        at(6).forEach((r, i) => { eq3(out.directions[i], r.slice(4, 7), `case ${id} step ${s} direction ${i}`); checked++; });
        at(7).forEach((r, e) => { eq3(out.normals[e], r.slice(4, 7), `case ${id} step ${s} normal ${e}`); checked++; });
        if (cable) normals = out.normals;
        at(8).forEach((r, m) => {
            eq3(out.markers[m].position, r.slice(4, 7), `case ${id} step ${s} marker ${m}`);
            eq3(out.markers[m].velocity, r.slice(7, 10), `case ${id} step ${s} marker ${m}`);
            checked++;
        });
        at(9).forEach((r, m) => { eq3(out.accelerations[m], r.slice(4, 7), `case ${id} step ${s} acceleration ${m}`); checked++; });
        at(13).forEach(r => {
            eq3((r[4] ? out.forces.implicit : out.forces.explicit)[r[3]], r.slice(5, 8), `case ${id} step ${s} force ${r[3]}`);
            checked++;
        });
    }
}
assert.equal(checked, all.length, "rows left unchecked");

// Rejections: an unknown kind or mode, an element index out of range, a marker on a missing element, a degenerate
// segment, mismatched lengths.
const node = { positions: [[0, 0, 0], [1, 0, 0], [1, 1, 0]], velocities: [[0, 0, 0], [0, 0, 0], [0, 0, 0]],
    accelerations: [[0, 0, 0], [0, 0, 0], [0, 0, 0]] };
const base = { kind: "shell", elements: [[0, 1, 2]], markers: [{ element: 0, coords: [0.2, 0.3, 0.01] }], nodes: node,
    derivatives: [[1, 2, 3]], markerMass: 0.1 };
const ok = sph.feaMarkers(base);
assert.equal(ok.markers.length, 1);
for (const bad of [{ kind: "beam" }, { nodeDirections: "other" }, { elements: [[0, 1, 3]] }, { markers: [{ element: 1, coords: [0, 0, 0] }] },
    { kind: "cable", elements: [[0, 0]], normals: [[0, 1, 0]], markers: [{ element: 0, coords: [0.5, 0, 0] }] },
    { derivatives: [] }, { kind: "cable", elements: [[0, 1]], normals: [] }, { markerMass: NaN }]) {
    assert.throws(() => sph.feaMarkers({ ...base, ...bad }));
}
// A cable folded back on itself: the two unit directions at the middle node cancel, so AVERAGE has no direction there.
// UpdateMeshMarker1DState computes the averages in the AVERAGE mode only, so NONE and EXACT place the markers.
const folded = { kind: "cable", elements: [[0, 1], [1, 2]], normals: [[0, 1, 0], [0, 1, 0]], markers: [{ element: 1, coords: [0.25, 0.1, 0] }],
    nodes: { ...node, positions: [[0, 0, 0], [1, 0, 0], [0, 0, 0]], directions: [[1, 0, 0], [0, 0, 1], [-1, 0, 0]] } };
assert.throws(() => sph.feaMarkers({ ...base, ...folded, nodeDirections: "average" }));
const straight = sph.feaMarkers({ ...base, ...folded, nodeDirections: "none" });
assert.deepEqual(straight.markers[0].position, [0.75, 0.1, 0]);
assert.deepEqual(straight.directions, [[0, 0, 0], [0, 0, 0], [0, 0, 0]]);
assert.ok(sph.feaMarkers({ ...base, ...folded, nodeDirections: "exact" }).markers[0].position.every(Number.isFinite));

// The largest accepted mesh: 2^17 markers on one shell triangle (the force map of one node sums all of them), below
// 96 MiB; one more marker is refused before the export allocates.
const many = n => ({ ...base, markers: Array.from({ length: n }, () => ({ element: 0, coords: [0.25, 0.25, 0] })),
    derivatives: Array.from({ length: n }, () => [1, 0, -1]) });
const big = sph.feaMarkers(many(2 ** 17));
assert.equal(big.markers.length, 2 ** 17);
assert.ok(Math.abs(big.forces.explicit[2][0] - 2 ** 17 * 0.1 * 0.5) < 1e-6);
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `memory ${memory.buffer.byteLength}`);
assert.throws(() => sph.feaMarkers(many(2 ** 17 + 1)));
console.log(`sph_fea_markers: ${checked} rows bit for bit, memory ${memory.buffer.byteLength} bytes at 2^17 markers`);
