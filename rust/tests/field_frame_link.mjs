// Replays field-frame-link.csv (ChLinkFieldFrame of
// src/chrono/fea/multiphysics) through WebAssembly with
// createFieldFrameLink, as field_frame_link.rs does natively. Tolerance,
// declared before the comparison: 1e-15 relative (absolute below 1); the
// rotations are products of a few matrices or quaternions.
const TOLERANCE = 1e-15;
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldFrameLink } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const links = await createFieldFrameLink(await readFile(path));
const rows = (await readFile(new URL("field-frame-link.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

// QuatFromAngleAxis.
const q = (angle, axis) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
let compared = 0, worst = 0;
function compare(what, got, want) {
    assert.equal(got.length, want.length, `${what}: length`);
    got.forEach((g, i) => {
        const e = Math.abs(g - want[i]) / Math.max(Math.abs(want[i]), 1);
        assert.ok(e <= TOLERANCE, `${what}[${i}]: ${g} against ${want[i]}`);
        worst = Math.max(worst, e);
        ++compared;
    });
}
const frame = f => [...f.position, ...f.rotation];
const settings = c => ({
    node: [1.1, 2.2, 2.9], body: { position: [0.1, 0.2, 0.3], rotation: q(0.3, [0, 0, 1]) },
    at: c === 2 ? [0.5, -1, 2] : null,
    moved: { node: [1.3, 2.1, 2.7], body: { position: [0.2, 0.4, -0.3], rotation: q(0.4, [1 / 3, 2 / 3, 2 / 3]) } },
    multipliers: [0.7, -1.1, 2.3], c: 0.5, recoveryClamp: 0.01, rightHandSides: [0.25, 0.5, 0.75], factor: 2,
    reactFactor: 0.5, attachInBody: [0.1, 0.2, 0.3], attachAbsolute: [1, 1, 1],
    referenceInBody: { position: [0, 0.5, 0], rotation: q(0.2, [1, 0, 0]) },
    referenceAbsolute: { position: [1, 0, 0], rotation: q(0.6, [0, 1, 0]) },
});

for (const c of [1, 2]) {
    const row = kind => rows.find(r => r[0] === kind && r[1] === c).slice(2);
    const r = links.evaluate(settings(c));
    compare("initialize", [r.numAffectedCoords, r.numConstraintsBilateral, ...r.attachPosition, ...r.attachRotation,
        ...r.violation, ...frame(r.frameNodeAbs), ...frame(r.frame2Abs)], row(0));
    // The class adds into R = (0.1 i) and Qc = (1, 2, 3, 4) at offset 1; the
    // unclamped and clamped loads both start from Qc.
    const base = Array.from({ length: 9 }, (_, i) => 0.1 * i);
    compare("residuals", [...base.map((b, i) => b + r.cqL[i]), 1, ...r.loadC.map((v, i) => i + 2 + v), 1,
        ...r.loadCClamped.map((v, i) => i + 2 + v)], row(1));
    compare("reactions", [...r.reactionOnNode, ...r.reactionOnBody, ...r.reactionOnNode, ...r.reactionOnBody, 0, 0,
        ...r.reactionOnNode, ...r.descriptorRightHandSides, ...r.fromDescriptor, ...r.rightHandSidesReset,
        ...r.rightHandSidesLoadC, ...r.rightHandSidesLoadCt, ...r.fetchedReaction], row(2));
    const copy = [...frame(r.referenceAbsolute), ...r.fetchedReaction];
    compare("attachment", [...r.attachInBodyPosition, ...r.attachAbsolutePosition, ...frame(r.referenceInBody),
        ...frame(r.referenceAbsolute), ...copy, ...copy], row(3));
    // GetConstrainedBodyFrame and Update; the compiled ArchiveOut writes no
    // character, the archive here holds the attachment and the reaction.
    const [sameBody, time, characters, ...reaction] = row(4), { clone } = links.evaluate({ ...settings(c), bodyIndex: 7, time });
    assert.deepEqual([sameBody, characters, clone.bodyIndex, clone.time], [1, 0, 7, time]);
    compare("reaction after ArchiveIn", clone.restored.reactionOnNode, reaction);
    assert.deepEqual(clone.archive, copy);
    assert.deepEqual([...frame(clone.restored.reference), ...clone.restored.reactionOnNode], copy);
}

// Rejections: a nonfinite pose or a missing vector.
assert.throws(() => links.evaluate({ ...settings(1), at: [NaN, 0, 0] }));
assert.throws(() => links.evaluate({ ...settings(1), multipliers: [1, 2] }));
assert.throws(() => links.evaluate({ ...settings(1), time: NaN }));
assert.throws(() => links.evaluate({ ...settings(1), reactFactor: Number.MAX_VALUE, multipliers: [2, 2, 2] }));
assert.throws(() => links.evaluate({ ...settings(1), recoveryClamp: -1 }));
assert.throws(() => links.evaluate({ ...settings(1), bodyIndex: -1 }));
assert.throws(() => links.evaluate({ ...settings(1), moved: { node: [0, 0, 0] } }));
assert.equal(links.evaluate(settings(1)).violation.length, 3);
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field_frame_link: ${rows.length} rows, ${compared} values, largest relative error ${worst}`);
