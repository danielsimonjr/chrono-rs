// Replay fea-contact-surfaces.csv (src/tests/rust/fea-contact-surfaces.sh) through createFeaContactSurface:
// AddAllSegments, the node cloud additions with DisableSelfCollisions, ConstructFromTrimesh and OutputSimpleMesh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaContactSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-contact-surfaces.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const of = kind => rows.filter(r => r[0] === kind && r[1] >= 0);
const summary = kind => rows.find(r => r[0] === kind && r[1] === -1);
const box = s => [...s.aabb().min, ...s.aabb().max];

async function surface(kind) {
    const s = await createFeaContactSurface(module, { kind, physicsItem: 0 });
    for (const r of of(0)) s.addNode({ kind: r[2] === 1 ? "xyzrot" : "xyz", pos: r.slice(3, 6), posDt: r.slice(6, 9) });
    return s;
}

// ChContactSurfaceSegmentSet::AddAllSegments
const seg = await surface("segmentSet");
seg.addAllSegments([
    { type: "cable", nodes: [3, 4] }, { type: "euler", nodes: [11, 12] }, { type: "ancf3333", nodes: [6, 7, 8] },
    { type: "cable", nodes: [4, 5] }, { type: "ancf3243", nodes: [9, 10] }, { type: "euler", nodes: [12, 13] },
    { type: "cable", nodes: [5, 3] }], 0.015);
const segList = [...seg.segmentsXYZ(), ...seg.segmentsXYZRot()];
assert.equal(segList.length, of(1).length);
segList.forEach((i, k) => {
    const c = seg.contactable(i), r = of(1)[k];
    assert.deepEqual([Number(c.contactableType() === "TWO_66"), c.node(0), c.node(1), Number(c.ownsNode(0)),
        Number(c.ownsNode(1)), seg.collisionModel(i).radius], r.slice(2, 8));
});
assert.equal(seg.numSegments(), summary(1)[2]);
assert.deepEqual(box(seg), summary(1).slice(3, 9));
assert.throws(() => seg.addAllSegments([{ type: "cable", nodes: [0, 1] }, { type: "euler", nodes: [0, 1] }]), RangeError);
assert.equal(seg.numSegments(), 8);

// ChContactSurfaceNodeCloud::AddNode, AddAllNodes, AddNodesFromNodeSet
const cloud = await surface("nodeCloud");
cloud.addCloudNode(1, 0.01);
cloud.disableSelfCollisions(3);
cloud.addAllNodes(0.02);
cloud.addNodesFromNodeSet([2, 12, 6], 0.03);
const cloudList = [...cloud.nodes(), ...cloud.nodesRot()];
assert.equal(cloudList.length, of(2).length);
cloudList.forEach((i, k) => {
    const c = cloud.contactable(i), m = cloud.collisionModel(i), r = of(2)[k];
    assert.deepEqual([Number(c.contactableType() === "ONE_6"), c.node(0), m.radius, m.familyGroup, m.familyMask],
        r.slice(2, 7));
});
assert.deepEqual([cloud.numNodes(), cloud.numNodesRot()], summary(2).slice(2, 4));
assert.deepEqual(box(cloud), summary(2).slice(4, 10));
assert.equal(cloud.cloudNode(1), 1);
assert.equal(cloud.cloudNodeRot(0), 12);
assert.deepEqual(cloud.nodesField(), []);
assert.equal(cloud.selfCollide(), false);
assert.equal(cloud.collisionFamily(), 3);
assert.throws(() => cloud.addNodesFromNodeSet([2, 99]), RangeError);
assert.throws(() => cloud.disableSelfCollisions(15), RangeError);
assert.equal(cloud.numNodes(), 14);

// ChContactSurfaceMesh::ConstructFromTrimesh, GetNumTriangles, GetNumVertices, OutputSimpleMesh
const mesh = await createFeaContactSurface(module, { kind: "mesh" });
const first = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0.2], [2, 0.5, 0], [0.5, 1.5, 0.3]];
mesh.constructFromTrimesh(first, [[0, 1, 2], [2, 1, 3], [3, 1, 4], [2, 3, 5], [1, 2, 5], [4, 3, 5]], 0.01);
mesh.disableSelfCollisions(2);
mesh.constructFromTrimesh([[0, 0, 2], [1, 0, 2], [0, 1, 2], [1, 1, 2.5]], [[0, 1, 2], [1, 3, 2]], 0.05);
const faces = mesh.trianglesXYZ();
assert.equal(faces.length, of(3).length);
faces.forEach((i, k) => {
    const c = mesh.contactable(i), m = mesh.collisionModel(i), r = of(3)[k];
    assert.deepEqual([0, 1, 2].map(j => c.node(j)), r.slice(2, 5));
    assert.deepEqual([0, 1, 2].map(j => Number(c.ownsNode(j))), r.slice(5, 8));
    assert.deepEqual([0, 1, 2].map(j => Number(c.ownsEdge(j))), r.slice(8, 11));
    assert.deepEqual([...m.wingNodes, m.radius, m.familyGroup], r.slice(11, 16));
    assert.equal(m.shapeType, "connectedTriangle");
});
assert.deepEqual([mesh.numTriangles(), mesh.numVertices()], summary(3).slice(2, 4));
assert.deepEqual(box(mesh), summary(3).slice(4, 10));
const simple = mesh.outputSimpleMesh();
assert.equal(simple.vertPos.length, of(4).length);
of(4).forEach((r, k) => assert.deepEqual([...simple.vertPos[k], ...simple.vertVel[k]], r.slice(2, 8)));
of(5).forEach((r, k) => assert.deepEqual([...simple.triangles[k], ...simple.ownsNode[k].map(Number),
    ...simple.ownsEdge[k].map(Number)], r.slice(2, 11)));
assert.deepEqual([mesh.trianglesXYZRot(), mesh.trianglesField()], [[], []]);
assert.throws(() => mesh.constructFromTrimesh(first, [[0, 1, 6]]), RangeError);
assert.throws(() => mesh.constructFromTrimesh(first, [[0, 1, 2]], -1), RangeError);
assert.equal(mesh.numTriangles(), 8);
const triplets = await createFeaContactSurface(module, { kind: "mesh" });
first.forEach(pos => triplets.addNode({ kind: "xyz", pos }));
triplets.addFacesFromTriplets([[0, 1, 2], [2, 1, 3], [3, 1, 4], [2, 3, 5], [1, 2, 5], [4, 3, 5]], 0.01);
for (let i = 0; i < 6; i++) assert.deepEqual(triplets.collisionModel(i).wingNodes, mesh.collisionModel(i).wingNodes);

// The owner physics item of the surface and of its proxies.
assert.equal(mesh.physicsItem(), null);
mesh.setPhysicsItem(4);
assert.equal(mesh.physicsItem(), 4);
assert.equal(mesh.contactable(0).physicsItem(), 4);
assert.throws(() => mesh.setPhysicsItem(-2), RangeError);
assert.equal(mesh.physicsItem(), 4);

// The largest accepted trimesh, one vertex above it, and the memory bound.
const big = await createFeaContactSurface(module, { kind: "mesh" });
const n = big.maxNodes();
const verts = Array.from({ length: n }, (_, i) => [i % 400, Math.floor(i / 400), 0]);
assert.throws(() => big.constructFromTrimesh([...verts, [0, 0, 1]], [[0, 1, 2]]), RangeError);
assert.equal(big.numVertices(), 0);
big.constructFromTrimesh(verts, Array.from({ length: 399 }, (_, i) => [i, i + 1, i + 400]));
assert.equal(big.numTriangles(), 399);
assert.ok(big.memoryBytes() < 96 * 2 ** 20, `memory ${big.memoryBytes()}`);
console.log("fea_contact_surfaces: segments, cloud and trimesh match");
