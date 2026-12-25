// Replays field-scalar-link.csv (the constraint terms of ChLinkField and
// ChLinkFieldField of src/chrono/fea/multiphysics) through WebAssembly with
// scalarLink of createFieldFrameLink, as field_scalar_link.rs does natively.
// All values must match exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldFrameLink } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const { scalarLink } = await createFieldFrameLink(await readFile(path));
const rows = (await readFile(new URL("field-scalar-link.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
const kinds = [null, "temperature", "scalar"];
const frame = f => [...f.position, ...f.rotation];
const settings = ([link, a, b]) => ({ first: { kind: kinds[a], state: 1.5, stateDt: 2.25 },
    second: link === 1 ? null : { kind: kinds[b], state: -0.75, stateDt: 0.5 },
    offset: 0.375, rate: -1.25, time: 0.7, c: 3, cVel: 5, factor: 2, rateFactor: 3, reaction: 0.625, previousReaction: -8 });
let compared = 0;
for (const row of rows) {
    const s = settings(row), free = scalarLink(s, { compiledQuirks: true });
    const clamped = scalarLink({ ...s, recoveryClamp: 0.125 }, { compiledQuirks: true });
    // The class adds the loads into Qc = (1, 2, 3) at offset 1.
    const got = [free.time, free.violation, 1, 2 + free.loadC, 3, 1, 2 + clamped.loadC, 3, 1, 2 + free.loadCt, 3,
        free.rightHandSideReset, free.rightHandSideLoadC, free.rightHandSideLoadCt, ...frame(free.frame1Abs), ...frame(free.frame2Abs)];
    assert.deepEqual(got, row.slice(3, -3));
    compared += got.length;
    // The compiled ArchiveOut writes no character, so ArchiveIn leaves the reaction -8.
    assert.deepEqual(row.slice(-3, -1), [0, -8]);
    assert.deepEqual([free.archive, free.restoredReaction], [[0.375, -1.25, 0.625], 0.625]);
    // GetReactionOnNode of one node is compiled with the opposite sign of the pair.
    assert.equal(free.reactionOnNode, row.at(-1));
    assert.equal(scalarLink(s).reactionOnNode, 0.625);
    compared += 1;
    // The documented results: the clamp holds, and the violation is the one that IntLoadConstraint_C loads.
    const documented = scalarLink({ ...s, c: 1, cVel: 1 });
    assert.equal(documented.violation, documented.loadC);
    assert.equal(documented.rightHandSideLoadC, 2 * documented.loadC);
    assert.equal(scalarLink({ ...s, recoveryClamp: 0.125 }).loadC, 0.125);
}
const base = settings(rows[2]);
assert.equal(scalarLink({ ...base, first: { ...base.first, kind: "potential" } }).loadC, scalarLink(base).loadC);
assert.throws(() => scalarLink({ ...base, first: { kind: "vector", state: 0, stateDt: 0 } }));
assert.throws(() => scalarLink({ ...base, second: { kind: "scalar", state: NaN, stateDt: 0 } }));
assert.throws(() => scalarLink({ ...base, recoveryClamp: -1 }));
assert.throws(() => scalarLink({ ...base, time: Infinity }));
assert.throws(() => scalarLink({ ...base, c: Number.MAX_VALUE, cVel: Number.MAX_VALUE }));
console.log(`field-scalar-link: ${compared} values equal through WebAssembly`);
