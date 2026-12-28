// Replay fea-contactables.csv (src/tests/rust/fea-contactables.sh) through createFeaContactSurface: the
// contactable proxies of ChContactSurfaceNodeCloud, ChContactSurfaceSegmentSet and ChContactSurfaceMesh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaContactSurface } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-contactables.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const row = (proxy, kind, index) => rows.find(r => r[0] === proxy && r[1] === kind && r[2] === index);
// Closed-form arithmetic in the C++ order: the values agree to rounding.
const TOL = 1e-11;
let worst = 0;
const near = (actual, expected, what) => {
    assert.equal(actual.length, expected.length, `${what}: length`);
    actual.forEach((a, i) => {
        const e = expected[i];
        assert.ok(Math.abs(a - e) <= TOL, `${what}[${i}]: ${a} vs ${e}`);
        worst = Math.max(worst, Math.abs(a - e));
    });
};

const kinds = { 5: "xyz", 6: "xyzrot", 7: "field" };
function nodeTable() {
    const out = [];
    for (const [proxy, ox, ow, fixed] of [[5, [2, 9, 20], [1, 7, 15], 2], [6, [30, 40, 50], [25, 34, 43], 1],
        [7, [60, 64, 68], [52, 56, 60], 0]]) {
        const r = row(proxy, 0, 0), kind = kinds[proxy];
        const np = kind === "xyzrot" ? 7 : 3, nv = kind === "xyzrot" ? 6 : 3;
        for (let i = 0; i < 3; i++) {
            const x = 18 + i * np, w = 18 + 3 * np + i * nv;
            out.push({
                kind, pos: r.slice(x, x + 3), posDt: r.slice(w, w + 3), fixed: i === fixed, offsetX: ox[i], offsetW: ow[i],
                ...(kind === "xyzrot" ? { rot: r.slice(x + 3, x + 7), angVelLocal: r.slice(w + 3, w + 6) } : {}),
            });
        }
    }
    const r = row(8, 0, 0);
    out.push({ kind: "xyz", pos: r.slice(21, 24), offsetX: 77, offsetW: 69 });
    out.push({ kind: "xyz", pos: r.slice(24, 27), offsetX: 74, offsetW: 66 });
    return out;
}

async function fixture(compiledQuirks) {
    const table = nodeTable();
    const make = async kind => {
        const s = await createFeaContactSurface(module, { kind, compiledQuirks, physicsItem: 7 });
        table.forEach(n => s.addNode(n));
        return s;
    };
    const cloud = await make("nodeCloud");
    [0, 3, 7].forEach(n => cloud.addCloudNode(n, 0.001));
    const segments = await make("segmentSet");
    segments.addSegment([0, 1]);
    segments.addSegment([3, 4]);
    const mesh = await make("mesh");
    for (const t of [[0, 1, 2], [3, 4, 5], [6, 7, 8], [0, 9, 10]]) mesh.addFace(t);
    return { cloud, segments, mesh, surface: p => p <= 2 ? [cloud, p] : p <= 4 ? [segments, p - 3] : [mesh, p - 5] };
}

const TYPES = ["UNKNOWN", "ONE_1", "ONE_2", "ONE_3", "ONE_4", "ONE_5", "ONE_6", "TWO_33", "TWO_66", "THREE_333", "THREE_666"];
const POINTS = [[0.31, 0.27, 0.42], [-0.45, 0.6, -0.2], [1.3, -0.4, 0.05], [0.1, 1.2, 0.9]];
const f = await fixture(true);
const d = await fixture(false);
const pr = row(9, 5, 0);
const contactPlane = [pr.slice(3, 6), pr.slice(6, 9), pr.slice(9, 12)];
let compared = 0;
for (let proxy = 0; proxy < 9; proxy++) {
    const [surface, index] = (proxy === 4 ? d : f).surface(proxy);
    const c = surface.contactable(index);
    const r0 = row(proxy, 0, 0);
    const np = c.numCoordsPos(), nv = c.numCoordsVel();
    assert.equal(c.contactableType(), TYPES[r0[3]]);
    assert.deepEqual([np, nv, c.contactableMass(), Number(c.isContactActive())], r0.slice(4, 8));
    assert.deepEqual([...c.constraintTuple(), 0, 0, 0].slice(0, 3), r0.slice(8, 11));
    const frame = c.collisionModelFrame();
    near([...frame.pos, ...frame.rot], r0.slice(11, 18), "frame");
    const x = c.stateBlockPos(), w = c.stateBlockVel();
    near(x, r0.slice(18, 18 + np), `proxy ${proxy} pos block`);
    near(w, r0.slice(18 + np, 18 + np + nv), `proxy ${proxy} vel block`);
    const dw = Array.from({ length: nv }, (_, i) => 0.01 * (i + 1) * (i % 2 ? -1 : 1));
    const xn = c.incrementState(x, dw);
    near(xn, row(proxy, 1, 0).slice(3), `proxy ${proxy} increment`);
    const wn = w.map((v, i) => v + 0.05 * (i + 2) * (i % 3 ? 1 : -1));
    POINTS.forEach((point, ip) => {
        const r = row(proxy, 2, ip);
        const torque = ip === 0 ? [0, 0, 0] : [0.3, 0.2 * ip, -0.4];
        const out = c.pointQuery({ point, force: [1.5 - ip, -2 + 0.5 * ip, 0.7], torque, systemSize: 80, qOffset: 2,
            qSize: 22, contactPlane, second: ip % 2 === 1, x: xn, w: wn });
        near(out.uv, r.slice(3, 5), `proxy ${proxy} point ${ip} uv`);
        near(out.contactPoint, r.slice(5, 8), `proxy ${proxy} point ${ip} contactPoint`);
        near(out.contactPointSpeed, r.slice(8, 11), "contactPointSpeed");
        near(out.contactPointSpeedAbs, r.slice(11, 14), "contactPointSpeedAbs");
        near(out.loadResidualF, r.slice(14, 94), `proxy ${proxy} point ${ip} loadResidualF`);
        near(out.computeQ, r.slice(94, 116), `proxy ${proxy} point ${ip} computeQ`);
        const j = out.jacobianForContactPart;
        [j.n, j.u, j.v].forEach((v, k) => near([...v, ...Array(18 - v.length).fill(0)], r.slice(116 + 18 * k, 134 + 18 * k),
            `proxy ${proxy} point ${ip} jacobianForContactPart ${k}`));
        compared++;
    });
    if (proxy >= 5) {
        const r = row(proxy, 3, 0);
        const dv = Array.from({ length: 20 }, (_, i) => 0.02 * (i + 1) * (i % 2 ? 1 : -1));
        const l = c.loadable({ posOffset: 1, velOffset: 1, xSize: 22, wSize: 19, incrementOffsetX: 1, incrementOffsetV: 2, dv });
        near([l.loadableNumCoordsPos, l.loadableNumCoordsVel, l.numFieldCoords, l.numSubBlocks], r.slice(3, 7), "loadable counts");
        near(l.subBlocks.flatMap(b => [b.offset, b.size, Number(b.active)]), r.slice(7, 16), "subBlocks");
        assert.equal(l.loadableVariables, r[16]);
        near(l.loadableStateBlockPos, r.slice(17, 39), "loadableStateBlockPos");
        near(l.loadableStateBlockVel, r.slice(39, 58), "loadableStateBlockVel");
        near(l.loadableStateIncrement, r.slice(58, 80), "loadableStateIncrement");
        [[0.2, 0.3], [0.6, 0.1], [-0.1, 0.5]].forEach(([u, v], k) => {
            const r = row(proxy, 4, k);
            const force = Array.from({ length: l.numFieldCoords }, (_, i) => 1.25 * (i + 1) - 3.5 + k);
            const nf = c.computeNF(u, v, force);
            near([...nf.q, ...Array(18 - nf.q.length).fill(0)], r.slice(3, 21), "computeNF");
            near([nf.detJ, ...nf.normal], r.slice(21, 25), "detJ and normal");
            assert.equal(Number(nf.isTriangleIntegrationNeeded), r[25]);
        });
    }
}
assert.equal(compared, 36);
console.log(`fea_contactables: 36 point queries, largest error ${worst}`);

// The documented rotation node and segment.
assert.equal(d.cloud.contactable(1).contactableType(), "ONE_6");
assert.equal(d.cloud.contactable(1).stateBlockPos().length, 7);
assert.notEqual(d.cloud.contactable(1).stateBlockPos()[3], 0);
const seg = d.segments.contactable(1), sx = seg.stateBlockPos();
const p = [0.7, 0.1, 0.5];
const q = seg.pointQuery({ point: p, systemSize: 80, qSize: 12, x: sx, w: seg.stateBlockVel() });
const u = q.uv[0];
q.contactPoint.forEach((v, k) => assert.ok(Math.abs(v - (sx[k] * (1 - u) + sx[7 + k] * u)) < 1e-15));

// Ownership, nodes and containers; rejected calls leave the state unchanged.
const mesh = d.mesh, t = mesh.contactable(0);
assert.equal(t.node(2), 2);
assert.equal(t.node(3), null);
assert.deepEqual(t.pos(1), nodeTable()[1].pos);
assert.equal(t.ownsNode(0), true);
assert.equal(t.ownsEdge(2), true);
assert.equal(d.segments.contactable(0).ownsEdge(0), null);
assert.equal(t.physicsItem(), 7);
assert.equal(t.hasContactSurface(), true);
mesh.setNodeOwnership(0, [false, true, false]);
mesh.setEdgeOwnership(0, [true, false, false]);
mesh.setContactSurface(0, false);
assert.deepEqual([t.ownsNode(0), t.ownsNode(1), t.ownsEdge(1)], [false, true, false]);
assert.equal(t.physicsItem(), null);
assert.equal(t.hasContactSurface(), false);
mesh.setNodes(0, [1, 2, 0]);
assert.equal(t.node(0), 1);
assert.throws(() => mesh.setNodes(0, [1, 2, 3]), RangeError);
assert.throws(() => mesh.setNodes(0, [1, 2]), RangeError);
assert.throws(() => mesh.setEdgeOwnership(9, [true, true, true]), RangeError);
assert.throws(() => d.segments.setEdgeOwnership(0, [true, true, true]), RangeError);
assert.equal(t.node(0), 1);
assert.throws(() => t.incrementState(sx.slice(0, 8), [0, 0, 0, 0, 0, 0, 0, 0, 0]), RangeError);
assert.throws(() => t.pointQuery({ point: [1, 0, 0], systemSize: 16, qSize: 9, x: t.stateBlockPos(), w: t.stateBlockVel() }), RangeError);
assert.throws(() => d.segments.contactable(0).computeNF(0.2, 0.2, [1, 2, 3]), RangeError);
assert.throws(() => mesh.addFace([0, 1, 3]), RangeError, "mixed node kinds");
assert.throws(() => mesh.addFace([0, 1, 99]), RangeError);
assert.throws(() => d.cloud.addSegment([0, 1]), RangeError);
assert.throws(() => mesh.addNode({ kind: "xyz", pos: [0, 0, NaN] }), RangeError);
assert.throws(() => mesh.addNode({ kind: "xyz", pos: [0, 0, 0], offsetW: 2 ** 25 }), RangeError);
assert.equal(mesh.nodeCount(), 11);
assert.throws(() => t.pointQuery({ point: [1, 0, 0], systemSize: 2 ** 20 + 1, x: t.stateBlockPos(), w: t.stateBlockVel() }), RangeError);

// The largest node table and one node above it, within the memory bound.
const big = await createFeaContactSurface(module, { kind: "nodeCloud" });
const max = big.maxNodes();
for (let i = 0; i < max; i++) big.addNode({ kind: "xyz", pos: [i, 0, 0] });
assert.throws(() => big.addNode({ kind: "xyz", pos: [0, 0, 0] }), RangeError);
assert.equal(big.nodeCount(), max);
const huge = big.contactable;
assert.ok(typeof huge === "function");
big.addCloudNode(max - 1);
const last = big.contactable(0).pointQuery({ point: [0, 0, 0], systemSize: 2 ** 20, qSize: 3, x: [max - 1, 0, 0], w: [0, 0, 0] });
assert.equal(last.loadResidualF.length, 2 ** 20);
assert.ok(big.memoryBytes() < 96 * 2 ** 20, `memory ${big.memoryBytes()}`);
