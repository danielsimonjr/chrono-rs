// Replays field-builder.csv (ChBuilderVolumeBox and ChBuilderVolumeBoxTetra
// on a rotated box, the face search of ChSurfaceOfModel and eight
// EULER_IMPLICIT steps of a ChFEModelThermal with heat loads on the builder
// faces) through WebAssembly, with the tolerances of field_builder.rs: 1e-15
// m for positions, exact connectivity and faces (the searches as sets), 1e-11
// of the largest change from 300 K for temperatures.
const POSITION = 1e-15;
const TEMPERATURE = 1e-11;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldHeat } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { volumeBox, surface, surfaceFaces, model } = await createFieldHeat(await readFile(path));
const all = (await readFile(new URL("field-builder.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const axis = [1, 2, 2].map(v => v / 3), half = 0.2;
const rotation = [Math.cos(half), ...axis.map(v => v * Math.sin(half))];
const hexFaces = [[0, 4, 7, 3], [1, 5, 6, 2], [0, 1, 5, 4], [2, 3, 7, 6], [0, 3, 2, 1], [4, 5, 6, 7]];
const tetFaces = [[1, 3, 2], [0, 2, 3], [0, 3, 1], [0, 1, 2]];
let compared = 0, worst = 0;
["hexahedra", "tetrahedra"].forEach((cells, c) => {
    const rows = kind => all.filter(r => r[0] === kind && r[1] === c);
    const box = volumeBox(cells, [3, 2, 2], [0.6, 0.3, 0.2], { position: [0.1, -0.2, 0.3], rotation });
    const nodeRows = rows(1);
    assert.equal(box.nodes.length, nodeRows.length);
    for (const r of nodeRows) box.nodes[r[2]].forEach((x, i) => {
        const e = Math.abs(x - r[3 + i]);
        assert.ok(e <= POSITION, `${cells} node ${r[2]}`);
        worst = Math.max(worst, e / POSITION);
        compared += 1;
    });
    assert.deepEqual(box.elements, rows(2).map(r => r.slice(3)));
    const map = c === 0 ? hexFaces : tetFaces;
    const nodesOf = ([e, f]) => map[f].map(i => box.elements[e][i]);
    assert.deepEqual(box.faces.flatMap((list, s) => list.map(f => [s, ...nodesOf(f)])), rows(3).map(r => r.slice(2)));
    const sorted = list => list.map(f => nodesOf(f).join(" ")).sort();
    const far = box.nodes.map((_, i) => i).filter(i => Math.floor(i / 9) === 3);
    assert.deepEqual(sorted(surfaceFaces(box.nodes, box.elements, { nodeSet: far })), rows(4).map(r => r.slice(2).join(" ")).sort());
    assert.deepEqual(sorted(surfaceFaces(box.nodes, box.elements, { boundary: true, compiledQuirks: true })),
        rows(5).map(r => r.slice(2).join(" ")).sort());
    assert.equal(surfaceFaces(box.nodes, box.elements, { boundary: true }).length, box.faces.flat().length);
    // ChSurfaceOfModel: Getmodel, Setmodel, AddFace twice and GetFaces.
    const [, , none, set, twice, total] = rows(7)[0], s = surface(), mesh = { nodes: box.nodes, elements: box.elements };
    assert.equal(Number(s.getModel() === null), none);
    assert.throws(() => s.addFace([0, 2]));
    assert.throws(() => s.addFacesFromNodeSet(far));
    assert.throws(() => s.addFacesFromBoundary());
    s.setModel(mesh);
    assert.equal(Number(s.getModel() === mesh), set);
    s.addFace([0, 2]);
    s.addFace([0, 2]);
    assert.equal(s.faces().length, twice);
    s.addFacesFromNodeSet(far);
    assert.equal(s.faces().length, total);
    for (const r of rows(8)) assert.deepEqual(nodesOf(s.faces()[r[2]]), r.slice(3));
    const before = s.faces();
    for (const face of [[box.elements.length, 0], [0, 6], [0, 0.5], [0]]) assert.throws(() => s.addFace(face));
    assert.throws(() => s.addFacesFromNodeSet([box.nodes.length]));
    assert.deepEqual(s.faces(), before);
    s.addFacesFromBoundary();
    assert.deepEqual(s.faces().slice(before.length), surfaceFaces(box.nodes, box.elements, { boundary: true }));
    // The loaded model; the face loads repeat the compiled ChLoad scatter.
    const elementLoads = [
        ...box.faces[1].map(([element, face]) => ({ element, face, load: { flux: 1500 }, order: 2, compiledQuirks: true })),
        ...box.faces[5].map(([element, face]) => ({ element, face, load: { convection: 25, fluid: 280 }, order: 2, compiledQuirks: true })),
    ];
    const fixed = [0, 1, 2, 3, 4, 5, 6, 7, 8];
    const states = model({ conductivity: 45, specificHeat: 480, density: 7800 }, box.nodes, box.elements,
        { temperatures: box.nodes.map((_, i) => i < 9 ? 320 : 300), fixed, elementLoads, steps: 8, dt: 20, maxIterations: 10, tolerance: 1e-6 });
    const expected = rows(6);
    assert.equal(states.length, expected.length);
    const scale = Math.max(...expected.flatMap(r => r.slice(6).map(t => Math.abs(t - 300))));
    states.forEach((s, k) => {
        const r = expected[k];
        if (k > 0) {
            assert.equal(s.iterations, r[4]);
            assert.equal(s.converged, r[5] === 1);
        }
        s.temperatures.forEach((t, i) => {
            const e = Math.abs(t - r[6 + i]) / scale;
            assert.ok(e <= TEMPERATURE, `${cells} step ${k} node ${i}: ${t} vs ${r[6 + i]}`);
            worst = Math.max(worst, e / TEMPERATURE);
            compared += 1;
        });
    });
});
// Rejections: zero layers, a nonpositive size, a zero rotation, an unknown
// cell kind, too many nodes, and a node set index out of range.
assert.throws(() => volumeBox("hexahedra", [0, 1, 1], [1, 1, 1]));
assert.throws(() => volumeBox("hexahedra", [1, 1, 1], [1, -1, 1]));
assert.throws(() => volumeBox("hexahedra", [1, 1, 1], [1, 1, 1], { rotation: [0, 0, 0, 0] }));
assert.throws(() => volumeBox("prisms", [1, 1, 1], [1, 1, 1]));
assert.throws(() => volumeBox("hexahedra", [15, 15, 15], [1, 1, 1]));
const unit = volumeBox("hexahedra", [1, 1, 1], [1, 1, 1]);
// The raw export refuses a node set followed by a stray value.
{
    const { instance: { exports: raw } } = await WebAssembly.instantiate(await readFile(path));
    const call = values => {
        const bytes = new Uint8Array(Float64Array.from(values).buffer);
        const at = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
        return raw.field_surface_faces(1, false);
    };
    const mesh = [8, ...unit.nodes.flat(), 1, 8, ...unit.elements[0], 0, 0];
    assert.equal(call([...mesh, 4, 1, 3, 5, 7]), 3);
    assert.equal(call([...mesh, 4, 1, 3, 5, 7, 0]), 0);
    assert.equal(call([...mesh, 4, 1, 3, 5]), 0);
}
// The largest face list, 65,536 faces, and one above, below 96 MiB.
{
    const compile = WebAssembly.instantiate;
    let memory;
    WebAssembly.instantiate = async (...args) => {
        const result = await compile(...args);
        memory = (result.exports ?? result.instance.exports).memory;
        return result;
    };
    const heat = await createFieldHeat(await readFile(path));
    WebAssembly.instantiate = compile;
    // 2,000 hexahedra on 8 nodes: 12,000 faces of the full node set; then 922 of them give 5,532. The faces
    // of the elements that the second mesh lacks stay in the list.
    const stack = n => ({ nodes: unit.nodes, elements: Array(n).fill(unit.elements[0]) });
    const large = heat.surface(stack(2000)), every = unit.nodes.map((_, i) => i);
    for (let i = 0; i < 5; ++i) large.addFacesFromNodeSet(every);
    assert.throws(() => large.addFacesFromNodeSet(every), "72,000 faces");
    large.setModel(stack(922));
    large.addFacesFromNodeSet(every);
    for (let i = 0; i < 4; ++i) large.addFace([0, i]);
    assert.equal(large.faces().length, 65536);
    assert.throws(() => large.addFace([0, 0]));
    assert.equal(large.faces().length, 65536);
    assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
}
assert.throws(() => surfaceFaces(unit.nodes, unit.elements, { nodeSet: [8] }));
assert.deepEqual(surfaceFaces(unit.nodes, unit.elements, { boundary: true, compiledQuirks: true }).map(f => f[1]), [1, 3, 5]);
console.log(`field-builder: ${compared} values compared through WebAssembly, largest error at ${worst.toFixed(3)} of its tolerance`);
