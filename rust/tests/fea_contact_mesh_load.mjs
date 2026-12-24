// Replay fea-contact-mesh-load.csv (src/tests/rust/fea-contact-mesh-load.sh) through createFeaContactSurface
// contactMeshLoad: ChLoadContactSurfaceMesh OutputSimpleMesh, InputSimpleForces, GetForces, the residual of the
// node forces and SetContactMesh, then rejected calls and the largest sizes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaContactSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-contact-mesh-load.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const row = tag => rows.find(r => r[0] === tag).slice(1);
// Copies and one product by c: the values agree exactly.
const TOL = 0;
let largest = 0;
const near = (actual, expected, what) => {
    assert.equal(actual.length, expected.length, `${what}: length`);
    actual.forEach((a, i) => {
        const e = Math.abs(a - expected[i]);
        largest = Math.max(largest, e);
        assert.ok(e <= TOL, `${what}[${i}]: ${a} vs ${expected[i]}`);
    });
};

const s = await createFeaContactSurface(module, { kind: "mesh" });
for (const r of rows.filter(r => r[0] === 0)) {
    s.addNode({ kind: r[2] === 1 ? "xyzrot" : "xyz", pos: r.slice(3, 6), posDt: r.slice(6, 9), offsetW: r[9],
        fixed: r[10] === 1 });
}
for (const r of rows.filter(r => r[0] === 1)) s.addFace(r.slice(3, 6));
const load = s.contactMeshLoad({ compiledQuirks: true });
assert.equal(load.supportsCheckpoint(), true);
const m = load.outputSimpleMesh();
near([m.vertPos.length, m.triangles.length, ...m.vertPos.flat(), ...m.vertVel.flat(), ...m.triangles.flat()], row(2),
    "OutputSimpleMesh");
assert.deepEqual(load.getContactMesh(), { numTriangles: 6, numVertices: 8, numNodes: 8 });

const forcesRow = () => [load.getForces().length, ...load.getForces().flatMap(f => [f.node, ...f.force]),
    ...load.loadResidualF(new Array(36).fill(0), 1.5)];
const nv = m.vertPos.length;
const forces = [], indices = [];
for (let i = 0; i < nv + 2; ++i) {
    forces.push([1 + i, -0.5 * i, 0.25 * i * i]);
    indices.push(i < nv ? nv - 1 - i : (i === nv ? -1 : nv + 3));
}
forces.push([7, 8, 9]);
indices.push(0);
load.inputSimpleForces(forces, indices);
near(forcesRow(), row(3), "InputSimpleForces");
assert.equal(load.getForcesRot().length, 4);
// By default fixed node 2 (offset 6) takes no load.
const plain = s.contactMeshLoad();
plain.inputSimpleForces(forces, indices);
const node2 = load.getForces().filter(f => f.node === 2).map(f => f.force);
const expected = row(3).slice(-36);
node2.forEach(f => f.forEach((x, k) => { expected[6 + k] -= 1.5 * x; }));
near(plain.loadResidualF(new Array(36).fill(0), 1.5), expected, "fixed node");
load.setContactMesh();
near(forcesRow(), row(4), "SetContactMesh");
assert.equal(load.getForcesRot().length, 0);

// Rejected calls leave the forces unchanged.
load.inputSimpleForces([[1, 0, 0]], [1]);
const before = load.getForces();
assert.throws(() => load.inputSimpleForces([[1, 0, 0], [0, 1, 0]], [0]));
assert.throws(() => load.inputSimpleForces([[NaN, 0, 0]], [1]));
assert.throws(() => load.inputSimpleForces([[1, 0, 0]], [0.5]));
assert.throws(() => load.loadResidualF([0, 0], 1));
assert.throws(() => load.loadResidualF(new Array(36).fill(0), Infinity));
assert.deepEqual(load.getForces(), before);
const cloud = await createFeaContactSurface(module, { kind: "nodeCloud" });
assert.throws(() => cloud.contactMeshLoad());

// The largest residual (2^21 values) is returned; one value more is refused, within 96 MiB.
const MAX = 2 ** 21;
const r = load.loadResidualF(new Array(MAX).fill(0), 1);
assert.equal(r.length, MAX);
// Vertex 1 is node 1, at speed offset 3.
assert.deepEqual(r.slice(2, 7), [0, 1, 0, 0, 0]);
assert.throws(() => load.loadResidualF(new Array(MAX + 1).fill(0), 1));
// The largest force list (2^18) is taken; one force more is refused.
const many = 2 ** 18;
load.inputSimpleForces(Array.from({ length: many }, () => [1, 2, 3]), Array.from({ length: many }, (_, k) => k % 8));
assert.equal(load.getForces().length, many / 2);
assert.throws(() => load.inputSimpleForces(Array.from({ length: many + 1 }, () => [1, 2, 3]),
    new Array(many + 1).fill(0)));
assert.equal(load.getForces().length, many / 2);
assert.ok(s.memoryBytes() < 96 * 2 ** 20, `memory ${s.memoryBytes()}`);
console.log(`fea_contact_mesh_load: ${rows.length} rows, largest error ${largest}`);
