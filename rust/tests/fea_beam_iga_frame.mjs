// Replay fea-beam-iga-frame.csv (src/tests/rust/fea-beam-iga-frame.sh) through createFeaLinks beamIgaFrame:
// ChLinkBeamIGAFrame on three cubic IGA elements, then rejected calls and the largest element count.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaLinks } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-beam-iga-frame.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// The same formulas in the same order; a matrix product may round in the last bit.
const TOL = 1e-12;
let largest = 0;
const nodes = rows.filter(r => r[0] === 0).map(r => r.slice(2, 5));
const elements = rows.filter(r => r[0] === 1).map(r => ({ nodes: [0, 1, 2, 3].map(k => r[1] + k), knots: r.slice(2, 10) }));
const csysOf = (r, k) => ({ pos: r.slice(k, k + 3), rot: r.slice(k + 3, k + 7) });
const flat = c => [...c.pos, ...c.rot];

const links = await createFeaLinks(module);
const link = links.beamIgaFrame({ compiledQuirks: true });
assert.equal(link.getNumAffectedCoords(), 7);
assert.equal(link.getNumConstraintsBilateral(), 2);
assert.throws(() => link.constraintViolation());
for (const [k, row] of rows.filter(r => r[0] === 2).entries()) {
    links.setState({ nodes, bodies: [csysOf(row, 2)] });
    const outlet = csysOf(row, 9);
    if (k === 0) link.initialize(elements, 0);
    else if (k === 1) link.initialize(elements, 0, outlet.pos);
    else if (k === 2) link.setAttachReferenceInAbsoluteCoords(outlet);
    else if (k === 3) link.update();
    else if (k === 4) { link.setAttachPositionInAbsoluteCoords([4.5, -0.2, 2.0]); link.update(); }
    else { link.setAttachPositionInBodyCoords([2.0, 0.3, 0.6]); link.update(); }
    assert.deepEqual(link.getConstrainedElements(), elements);
    assert.equal(link.getConstrainedBodyFrame(), 0);
    assert.deepEqual(link.getAttachPosition(), link.getAttachReference().pos);
    const [a, b] = link.jacobian();
    const qc = link.loadConstraintC(1);
    link.constraintsFetchReact([0.7, -1.3], 2);
    const out = [link.activeElement(), link.getNumAffectedCoords(), ...flat(link.getAttachReference()),
        ...flat(link.getFrameBodyAbs()), ...link.constraintViolation(), ...a, ...b, ...qc, ...link.getReactionOnSpline(),
        ...link.getReactionOnBody(), ...link.stateGatherReactions()];
    const expected = row.slice(16);
    assert.equal(out.length, expected.length);
    out.forEach((x, i) => {
        largest = Math.max(largest, Math.abs(x - expected[i]));
        assert.ok(Math.abs(x - expected[i]) <= TOL, `case ${k} value ${i}: ${x} vs ${expected[i]}`);
    });
}
assert.equal(link.compiledQuirks(), true);
assert.ok(Number.isFinite(link.tau()));

// The documented residual: IntLoadConstraint_C adds the violation, clamped on request.
const plain = links.beamIgaFrame();
plain.initialize(elements, 0, [4.5, -0.2, 2.0]);
plain.update();
const violation = plain.constraintViolation();
assert.deepEqual(plain.loadConstraintC(1), violation);
assert.deepEqual(plain.loadConstraintC(1, 1e-3), violation.map(x => Math.min(Math.max(x, -1e-3), 1e-3)));

// Rejected calls leave the link unchanged; archive round trip.
const before = plain.archiveOut();
assert.throws(() => plain.initialize([], 0));
assert.throws(() => plain.initialize(elements, 5));
assert.throws(() => plain.initialize([{ nodes: [0, 1], knots: [0, 1, 0, 1] }], 0));
assert.throws(() => plain.initialize([{ nodes: [0, 99], knots: [0, 0, 1, 1] }], 0));
assert.throws(() => plain.setAttachReferenceInBodyCoords({ pos: [0, 0, 0], rot: [2, 0, 0, 0] }));
assert.throws(() => plain.stateScatterReactions([1]));
assert.throws(() => plain.archiveIn([0, 0, 0]));
assert.deepEqual(plain.archiveOut(), before);
plain.stateScatterReactions([2, -3]);
assert.deepEqual(plain.getReactionOnBody(), [-0, -2, 3]);
const saved = plain.archiveOut();
plain.archiveIn(before);
plain.archiveIn(saved);
assert.deepEqual(plain.archiveOut(), saved);

// The largest element count (50000 linear elements) is taken; one more is refused, within 96 MiB.
const MAX = 50000;
const one = { nodes: [0, 1], knots: [0, 0, 1, 1] };
plain.initialize(Array.from({ length: MAX }, () => one), 0);
assert.equal(plain.getConstrainedElements().length, MAX);
assert.throws(() => plain.initialize(Array.from({ length: MAX + 1 }, () => one), 0));
assert.equal(plain.getConstrainedElements().length, MAX);
assert.ok(links.memoryBytes() < 96 * 2 ** 20, `memory ${links.memoryBytes()}`);
console.log(`fea_beam_iga_frame: ${rows.length} rows, largest error ${largest}`);
