// Replay fea-node-links.csv (src/tests/rust/fea-node-links.sh) through createFeaLinks: ChLinkNodeFrame,
// ChLinkNodeFrameGeneric, ChLinkNodeSlopeFrame, ChLinkNodeNode and ChLinkNodeFace, step by step in script order.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaLinks } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-node-links.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Closed-form arithmetic in the C++ order; the attachment rotation of the slope link is rebuilt from a product in
// the generator: rounding only.
const TOL = 1e-11;
let worst = 0, at = 0, steps = 0;

const links = await createFeaLinks(module);
const nodes = Array.from({ length: 9 }, () => [0, 0, 0]);
const slopes = Array.from({ length: 9 }, () => [0, 0, 0]);
const bodies = [0, 1].map(() => ({ pos: [0, 0, 0], rot: [1, 0, 0, 0] }));
function sync() {
    while (at < rows.length && (rows[at][0] === 0 || rows[at][0] === 9)) {
        const r = rows[at++];
        if (r[0] === 0) {
            nodes[r[1]] = r.slice(2, 5);
            slopes[r[1]] = r.slice(5, 8);
        } else {
            bodies[r[1]] = { pos: r.slice(2, 5), rot: r.slice(5, 9) };
        }
    }
    links.setState({ nodes, slopes, bodies });
}
function step(tag, f) {
    sync();
    const values = f();
    const r = rows[at];
    assert.deepEqual([r[0], r[1]], [tag, steps], `row ${at}`);
    const expected = r.slice(2);
    assert.equal(values.length, expected.length, `step ${steps}: length`);
    values.forEach((a, i) => {
        assert.ok(Math.abs(a - expected[i]) <= TOL, `step ${steps} [${i}]: ${a} vs ${expected[i]}`);
        worst = Math.max(worst, Math.abs(a - expected[i]));
    });
    at++;
    steps++;
}
const cs = c => [...c.pos, ...c.rot];
const wr = w => [...w.force, ...w.torque];
const frameRow = l => {
    assert.deepEqual(l.attachPosition(), l.attachReference().pos);
    return [l.numConstraintsBilateral(), l.numAffectedCoords(),
        ...[l.isConstrainedX(), l.isConstrainedY(), l.isConstrainedZ()].map(Number), ...cs(l.attachReference()),
        ...l.constraintViolation(), ...cs(l.frameNodeAbs()), ...l.reactionOnNode(), ...l.reactionOnBody(),
        ...wr(l.reaction1()), ...wr(l.reaction2()), ...l.stateGatherReactions()];
};
const slopeRow = l => [l.numConstraintsBilateral(), l.numAffectedCoords(), ...l.direction(), ...cs(l.attachReference()),
    ...l.constraintViolation(), ...cs(l.frameNodeAbs()), ...l.reactionOnNode(), ...l.reactionOnBody(),
    ...wr(l.reaction1()), ...wr(l.reaction2()), ...l.stateGatherReactions()];
const pairRow = l => [l.numConstraintsBilateral(), l.numAffectedCoords(), ...l.constraintViolation(),
    ...cs(l.frameNode1Abs()), ...cs(l.frameNode2Abs()), ...l.reactionOnNode1(), ...l.reactionOnNode2(),
    ...wr(l.reaction1()), ...wr(l.reaction2()), ...l.stateGatherReactions()];
const faceRow = l => [l.numConstraintsBilateral(), l.numAffectedCoords(), ...l.areaCoords(), l.offset(),
    ...cs(l.frameNodeAbs()), ...l.reactionOnNode(), ...l.reactionOnTriangle(), ...wr(l.reaction1()),
    ...wr(l.reaction2()), ...l.stateGatherReactions()];
const axisAngle = (pos, angle, axis) => {
    const s = Math.sin(angle * 0.5), c = Math.cos(angle * 0.5);
    return { pos, rot: [c, axis[0] * s, axis[1] * s, axis[2] * s] };
};

// ChLinkNodeFrame
const frame = links.addNodeFrame();
step(1, () => {
    frame.initialize(0, 0);
    assert.deepEqual([frame.constrainedNode(), frame.constrainedBodyFrame()], [0, 0]);
    return frameRow(frame);
});
step(1, () => frameRow(frame));
step(1, () => (frame.setAttachPositionInBodyCoords([0.1, 0.2, -0.3]), frameRow(frame)));
step(1, () => (frame.setAttachPositionInAbsoluteCoords([0.4, -0.1, 0.2]), frameRow(frame)));
step(1, () => (frame.setAttachReferenceInBodyCoords(axisAngle([0.05, 0.1, 0.15], 0.4, [0, 0.6, 0.8])), frameRow(frame)));
step(1, () => (frame.setAttachReferenceInAbsoluteCoords(axisAngle([0.2, 0.3, 0.4], -0.6, [0.8, 0, 0.6])), frameRow(frame)));
step(1, () => (frame.stateScatterReactions([1.5, -2, 0.25]), frameRow(frame)));
const frame2 = links.addNodeFrame();
step(1, () => (frame2.initialize(1, 1, [0.9, -0.1, 0.4]), frameRow(frame2)));

// ChLinkNodeFrameGeneric
const generic = links.addNodeFrameGeneric(true, false, true);
step(1, () => (generic.initialize(2, 0, [0.3, 1.0, -0.1]), frameRow(generic)));
step(1, () => (generic.initializeCsys(2, 1, axisAngle([0.25, 1.05, -0.15], 0.9, [0.6, 0, 0.8])), frameRow(generic)));
step(1, () => (generic.stateScatterReactions([3, -1]), frameRow(generic)));
step(1, () => (generic.setConstrainedCoords(false, true, true), frameRow(generic)));
step(1, () => (generic.stateScatterReactions([0.5, 0.75]), frameRow(generic)));
const generic2 = links.addNodeFrameGeneric();
step(1, () => (generic2.initialize(3, 0), frameRow(generic2)));

// ChLinkNodeSlopeFrame
const slope = links.addNodeSlopeFrame();
step(2, () => {
    slope.initialize(4, 0);
    assert.deepEqual([slope.constrainedNode(), slope.constrainedBodyFrame()], [4, 0]);
    return slopeRow(slope);
});
step(2, () => (slope.initialize(4, 1, [0.2, -0.5, 0.9]), slopeRow(slope)));
step(2, () => (slope.setDirectionInBodyCoords([1, 1, 0]), slopeRow(slope)));
step(2, () => (slope.setDirectionInAbsoluteCoords([0.3, 0.2, -0.7]), slopeRow(slope)));
step(2, () => slopeRow(slope));
step(2, () => (slope.stateScatterReactions([2.5, -1.5]), slopeRow(slope)));

// ChLinkNodeNode
const pair = links.addNodeNode();
step(3, () => {
    pair.initialize(0, 3);
    assert.deepEqual([pair.node1(), pair.node2()], [0, 3]);
    return pairRow(pair);
});
step(3, () => (pair.stateScatterReactions([0.1, 0.2, -0.3]), pairRow(pair)));

// ChLinkNodeFace with the compiled sign of the reaction on the triangle.
const a = links.addNodeFace({ compiledQuirks: true });
assert.equal(a.compiledQuirks(), true);
step(4, () => {
    a.initialize({ node: 3, kind: "xyz" }, { nodes: [0, 1, 2], kind: "xyz" });
    assert.deepEqual([a.point(), a.triangle()], [{ node: 3, kind: "xyz" }, { nodes: [0, 1, 2], kind: "xyz" }]);
    return faceRow(a);
});
step(4, () => (a.setAreaCoords(0.2, 0.3), a.setOffset(-0.05), faceRow(a)));
step(4, () => (a.stateScatterReactions([1, -2, 3]), faceRow(a)));
const b = links.addNodeFace({ compiledQuirks: true });
step(4, () => (b.initialize({ node: 3, kind: "xyz" }, { nodes: [5, 6, 7], kind: "xyzrot" }), faceRow(b)));
const c = links.addNodeFace({ compiledQuirks: true });
step(4, () => (c.initialize({ node: 8, kind: "xyzrot" }, { nodes: [0, 1, 2], kind: "xyz" }), faceRow(c)));
const d = links.addNodeFace();
d.setCompiledQuirks(true);
step(4, () => {
    d.initialize({ node: 8, kind: "xyzrot" }, { nodes: [5, 6, 7], kind: "xyzrot" });
    d.stateScatterReactions([-0.5, 0.25, 1]);
    return faceRow(d);
});
assert.equal(at, rows.length);
// The documented reaction on the triangle opposes the one on the node.
d.setCompiledQuirks(false);
assert.deepEqual(d.reactionOnTriangle(), [-0.5, 0.25, 1]);
assert.deepEqual(d.reactionOnNode(), [0.5, -0.25, -1]);
assert.deepEqual(d.reaction2().force, [-0.5, 0.25, 1]);

// Rejected calls change nothing.
const fresh = links.addNodeFrame();
assert.throws(() => fresh.constraintViolation());
assert.throws(() => fresh.initializeCsys(0, 0, { pos: [0, 0, 0], rot: [1, 0, 0, 0] }));
assert.throws(() => fresh.setConstrainedCoords(true, false, true));
assert.throws(() => fresh.initialize(99, 0));
assert.throws(() => fresh.initialize(0, 0, [NaN, 0, 0]));
assert.throws(() => fresh.setAttachReferenceInBodyCoords({ pos: [0, 0, 0], rot: [2, 0, 0, 0] }));
assert.equal(fresh.constrainedNode(), null);
assert.throws(() => frame.stateScatterReactions([1, 2]));
assert.deepEqual(frame.stateGatherReactions(), [1.5, -2, 0.25]);
assert.throws(() => a.initialize({ node: 3, kind: "xyz" }, { nodes: [0, 1, 2], kind: "xyz" }));
assert.throws(() => links.addNodeFace().initialize({ node: 3, kind: "field" }, { nodes: [0, 1, 2], kind: "xyz" }));
assert.throws(() => a.setOffset(Infinity));
assert.equal(a.offset(), -0.05);
assert.equal(links.addNodeFace().numAffectedCoords(), null);
assert.throws(() => links.setState({ nodes: [[0, 0, 0]], bodies: [{ pos: [0, 0, 0], rot: [1, 0, 0] }] }));
assert.equal(frame.constraintViolation().length, 3);

// Largest state and link count, and one above.
const max = links.maxLinks();
assert.equal(max, 100000);
const nMax = 100000;
links.setState({ nodes: Array.from({ length: nMax }, (_, k) => [k, 0, 0]),
    bodies: Array.from({ length: nMax }, (_, k) => ({ pos: [0, k, 0], rot: [1, 0, 0, 0] })) });
assert.throws(() => links.setState({ nodes: Array.from({ length: nMax + 1 }, () => [0, 0, 0]) }));
assert.equal(frame.constrainedNode(), 0);
while (links.linkCount() < max) links.addNodeNode();
assert.throws(() => links.addNodeNode());
assert.equal(links.linkCount(), max);
assert.ok(links.memoryBytes() < 96 * 2 ** 20, `memory ${links.memoryBytes()}`);
console.log(`fea_node_links: ${steps} link steps, largest error ${worst}`);
