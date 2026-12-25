// Replay fea-boundary-faces.csv (src/tests/rust/fea-boundary-faces.sh) through createFeaContactSurface:
// ChContactSurfaceMesh::AddFacesFromBoundary for every element type and for a field model. All values are exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaContactSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-boundary-faces.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const of = kind => rows.filter(r => r[0] === kind);

async function surface(source = module) {
    const s = await createFeaContactSurface(source, { kind: "mesh" });
    for (const r of of(0)) s.addNode({ kind: ["xyz", "xyzrot", "field"][r[2]], pos: r.slice(3, 6) });
    return s;
}
const types = ["tetrahedron", "tetrahedron", "hexahedron", "shell3423", "shell3443", "shell3833", "reissner", "bst",
    "euler", "ancf3243", "ancf3333", "cable", "fieldTetrahedron", "fieldHexahedron"];
const elements = field => of(1).filter(r => r[2] >= 12 === field).map(r => {
    const e = { type: types[r[2]], nodes: r.slice(3, 11).filter(n => n >= 0) };
    if (e.type.startsWith("ancf")) e.thickness = r.slice(12, 14);
    if (r[11] > 0) Object.assign(e, { outline: r.slice(12, 16), circular: r[11] === 2 });
    return e;
});

let compared = 0;
for (const run of of(2)) {
    const s = await surface();
    const list = elements(run[8] > 0);
    if (run[1] === 5) {
        s.addFacesFromBoundary(list, { sphereSwept: 0.01, includeCableElements: false, includeBeamElements: false });
    }
    const [ccw, includeCableElements, includeBeamElements] = run.slice(3, 6).map(Boolean);
    s.addFacesFromBoundary(list, { sphereSwept: run[2], ccw, includeCableElements, includeBeamElements });
    const lists = [s.trianglesXYZ(), s.trianglesXYZRot(), s.trianglesField()];
    assert.deepEqual(lists.map(l => l.length), run.slice(6, 9));
    const expected = of(3).filter(r => r[1] === run[1]);
    assert.equal(lists.flat().length, expected.length);
    lists.flat().forEach((i, k) => {
        const c = s.contactable(i), m = s.collisionModel(i);
        assert.deepEqual([...[0, 1, 2].map(j => c.node(j)), ...[0, 1, 2].map(j => Number(c.ownsNode(j))),
            ...[0, 1, 2].map(j => Number(c.ownsEdge(j))), ...m.wingNodes, m.radius], expected[k].slice(3, 16));
        compared++;
    });
}
assert.equal(compared, of(3).length);

const s = await surface();
const [cable] = elements(false);
const refuse = (extra, options) => {
    assert.throws(() => s.addFacesFromBoundary([cable, extra], options), RangeError, JSON.stringify([extra, options]));
    assert.equal(s.trianglesXYZ().length + s.trianglesXYZRot().length, 0);
};
refuse({ type: "bst", nodes: [0, 1, of(0).length] });
refuse({ type: "reissner", nodes: [0, 1, 2, 3] });
refuse({ type: "bst", nodes: [0, 1] });
refuse({ type: "plate", nodes: [0, 1] });
refuse({ type: "cable", nodes: [0, 1.5] });
refuse({ type: "cable", nodes: [0, 1], circular: true });
refuse({ type: "cable", nodes: [0, 1], outline: [0, NaN, 0, 1] });
refuse({ type: "ancf3243", nodes: [0, 1] });
refuse({ type: "ancf3243", nodes: [0, 1], thickness: [1e300, 1] });
refuse(cable, { sphereSwept: -1 });
refuse(cable, { sphereSwept: NaN });
refuse(cable, { defaultMargin: -1 });
refuse(cable, { ccw: 1 });

// The largest skin of tetrahedra: 50000 without a shared face give 200000 triangles. One element more is refused.
const instantiate = WebAssembly.instantiate;
let memory;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    memory = instance.exports.memory;
    return instance;
};
const big = await createFeaContactSurface(module, { kind: "mesh" });
WebAssembly.instantiate = instantiate;
const corners = 100000;
for (let i = 0; i < corners; i++) big.addNode({ kind: "xyz", pos: [i, i % 7, i % 11] });
const tetrahedra = Array.from({ length: 50000 }, (_, i) => ({ type: "tetrahedron",
    nodes: [i, (i + 1 + i % 3) % 50000, 50000 + i, 50000 + (i + 17) % 50000] }));
const more = { type: "bst", nodes: [0, 1, 2] };
assert.throws(() => big.addFacesFromBoundary([...tetrahedra, more]), RangeError);
assert.equal(big.numTriangles(), 0);
big.addFacesFromBoundary(tetrahedra);
assert.equal(big.numTriangles(), 200000);
assert.throws(() => big.addFacesFromBoundary([more]), RangeError);
// The most solid faces: 100000 hexahedra, none on the skin since each is there twice.
const hexahedra = Array.from({ length: 100000 }, (_, i) => ({ type: "hexahedron",
    nodes: Array.from({ length: 8 }, (_, k) => 8 * (i >> 1) % 99000 + k + (i >> 1) % 7) }));
big.addFacesFromBoundary(hexahedra);
assert.throws(() => big.addFacesFromBoundary([...hexahedra, more]), RangeError);
assert.equal(big.numTriangles(), 200000);
const bytes = memory.buffer.byteLength;
assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
console.log(`fea_boundary_faces: ${compared} faces equal, memory ${Math.ceil(bytes / 2 ** 20)} MiB`);
