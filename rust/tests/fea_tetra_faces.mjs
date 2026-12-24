// Replay fea-tetra-faces.csv (src/tests/rust/fea-tetra-faces.sh) through createFeaContactSurface().tetrahedronFace:
// ChTetrahedronFace GetNode, ShapeFunctions and its ChLoadableUV interface on the four faces of a tetrahedron.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaContactSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-tetra-faces.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const row = (f, k) => rows.find(r => r[0] === f && r[1] === k).slice(2);
// Closed-form arithmetic in the C++ order: the values agree to rounding.
const TOL = 1e-11;
let worst = 0;
const near = (actual, expected, what) => {
    assert.equal(actual.length, expected.length, `${what}: length`);
    actual.forEach((a, i) => {
        assert.ok(Math.abs(a - expected[i]) <= TOL, `${what}[${i}]: ${a} vs ${expected[i]}`);
        worst = Math.max(worst, Math.abs(a - expected[i]));
    });
};

// The table holds the compiled node-order normal of ChTetrahedronFace::ComputeNormal.
const surface = await createFeaContactSurface(module, { kind: "mesh", compiledQuirks: true });
const ids = rows.filter(r => r[0] === -1).map(r => surface.addNode({ kind: "xyz", pos: r.slice(2, 5), posDt: r.slice(5, 8),
    offsetX: r[8], offsetW: r[9], fixed: r[10] === 1 }));
assert.deepEqual(ids, [0, 1, 2, 3]);
const dv = Array.from({ length: 20 }, (_, i) => 0.02 * (i + 1) * (i % 2 ? 1 : -1));
for (let f = 0; f < 4; f++) {
    const face = surface.tetrahedronFace(ids, f);
    assert.equal(face.face, f);
    near([face.node(0), face.node(1), face.node(2), ...face.shapeFunctions(0.2, 0.3)], row(f, 0), "nodes");
    assert.equal(face.node(3), null);
    const l = face.loadable({ posOffset: 1, velOffset: 1, xSize: 22, wSize: 19, incrementOffsetX: 1, incrementOffsetV: 2, dv });
    near([l.loadableNumCoordsPos, l.loadableNumCoordsVel, l.numFieldCoords, l.numSubBlocks,
        ...l.subBlocks.flatMap(b => [b.offset, b.size, Number(b.active)]), l.loadableVariables,
        ...l.loadableStateBlockPos, ...l.loadableStateBlockVel, ...l.loadableStateIncrement], row(f, 1), "loadable");
    [[0.2, 0.3], [0.6, 0.1], [-0.1, 0.5]].forEach(([u, v], k) => {
        const force = [0, 1, 2].map(i => 1.25 * (i + 1) - 3.5 + k);
        const nf = face.computeNF(u, v, force);
        near([...nf.q, nf.detJ, ...face.computeNormal(u, v), Number(face.isTriangleIntegrationNeeded())], row(f, 2 + k), "ComputeNF");
    });
}
// Rejections: a fifth face, a missing node, a wrong field size, a system vector above 2^20.
assert.throws(() => surface.tetrahedronFace(ids, 4));
assert.throws(() => surface.tetrahedronFace([0, 1, 2, 9], 0).node(0));
const face = surface.tetrahedronFace(ids, 3);
assert.throws(() => face.computeNF(0.2, 0.3, [1, 2]));
assert.throws(() => face.shapeFunctions(NaN, 0));
assert.throws(() => face.loadable({ xSize: 2 ** 20 + 1, wSize: 9, dv: Array(9).fill(0) }));
assert.equal(face.loadable({ xSize: 2 ** 19, wSize: 9, dv: Array(9).fill(0) }).loadableNumCoordsPos, 9);
assert.ok(surface.memoryBytes() < 96 * 2 ** 20, `memory ${surface.memoryBytes()}`);
console.log(`fea_tetra_faces: 4 faces, largest error ${worst}`);

// Without compiledQuirks the normal is outward: the opposite of the node-order normal on a right-handed
// tetrahedron, the same on a left-handed one (ChLoadableUV::ComputeNormal documents an outward normal).
{
    const r = 1 / Math.sqrt(3);
    for (const [order, sign] of [[[0, 1, 2, 3], -1], [[0, 2, 1, 3], 1]]) {
        const unit = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
        for (const compiledQuirks of [false, true]) {
            const s = await createFeaContactSurface(module, { kind: "mesh", compiledQuirks });
            for (const i of order) s.addNode({ kind: "xyz", pos: unit[i] });
            const n = s.tetrahedronFace([0, 1, 2, 3], 0).computeNormal(0.2, 0.3);
            const want = compiledQuirks ? sign : 1;
            near(n, [want * r, want * r, want * r], `normal ${order} ${compiledQuirks}`);
        }
    }
}
console.log("fea_tetra_faces: outward and compiled normals checked");
