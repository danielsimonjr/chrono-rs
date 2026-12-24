// Replay fea-mesh-surface.csv (src/tests/rust/fea-mesh-surface.sh) through createFeaMeshSurface: ChMeshSurface
// AddFacesFromNodeSet on two tetrahedra, a hexahedron and a shell element, then AddFace, SetMesh and the limits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaMeshSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-mesh-surface.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const SETS = [[0, 1, 2, 3], [5, 6, 7, 8, 9, 10, 11, 12], [9, 10, 11, 12], [1, 2, 3, 4, 0], []];
const mesh = [{ tetrahedron: [0, 1, 2, 3] }, { hexahedron: [5, 6, 7, 8, 9, 10, 11, 12] }, { tetrahedron: [1, 2, 3, 4] },
    { shell: true }];
const KINDS = { tetrahedron: 0, hexahedron: 1, shell: 2 };
const encode = faces => [faces.length, ...faces.flatMap(f => [KINDS[f.kind], f.element, ...[0, 1, 2, 3].map(k => f.nodes[k] ?? -1)])];

for (const [k, set] of SETS.entries()) {
    const s = await createFeaMeshSurface(module, { mesh, compiledQuirks: true });
    s.addFacesFromNodeSet(set);
    assert.deepEqual(encode(s.getFaces()), rows[k].slice(1), `set ${k}`);
}
// The documented test covers all eight hexahedron nodes.
const all = await createFeaMeshSurface(module, { mesh });
all.addFacesFromNodeSet(SETS[2]);
assert.deepEqual(all.getFaces()[0], { kind: "hexahedron", element: 1, face: 5, nodes: [9, 10, 11, 12] });
assert.deepEqual(all.getMesh(), mesh);

// AddFace, SetMesh, GetMesh and rejected calls.
const s = await createFeaMeshSurface(module);
assert.equal(s.getMesh(), null);
assert.throws(() => s.addFace({ kind: "shell", element: 3 }));
assert.throws(() => s.addFacesFromNodeSet([0]));
s.setMesh(mesh);
s.addFace({ kind: "tetrahedron", element: 2, face: 1 });
assert.deepEqual(s.getFaces(), [{ kind: "tetrahedron", element: 2, face: 1, nodes: [4, 1, 3] }]);
assert.throws(() => s.addFace({ kind: "tetrahedron", element: 1, face: 0 }));
assert.throws(() => s.addFace({ kind: "hexahedron", element: 1, face: 6 }));
assert.throws(() => s.addFace({ kind: "shell", element: 9 }));
assert.equal(s.getFaces().length, 1);
s.addFacesFromNodeSet([]);
assert.equal(s.getFaces().length, 2, "an empty node set adds the shell only");
s.setMesh([]);
assert.deepEqual(s.getMesh(), []);
s.setMesh(null);
assert.equal(s.getMesh(), null);
assert.equal(s.getFaces().length, 2);

// The largest mesh fills the face list; one element more is refused.
const MAX = 200000;
const big = await createFeaMeshSurface(module, { mesh: Array.from({ length: MAX }, () => ({ shell: true })) });
big.addFacesFromNodeSet([]);
assert.equal(big.getFaces().length, MAX);
assert.throws(() => big.addFace({ kind: "shell", element: 0 }));
assert.throws(() => big.setMesh(Array.from({ length: MAX + 1 }, () => ({ shell: true }))));
assert.equal(big.getMesh().length, MAX);
assert.ok(big.memoryBytes() < 96 * 2 ** 20, `memory ${big.memoryBytes()}`);
console.log(`fea_mesh_surface: ${SETS.length} node sets match`);
