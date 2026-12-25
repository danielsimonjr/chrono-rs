// Replays field-scalar-link.csv (the constraint terms of ChLinkField and
// ChLinkFieldField of src/chrono/fea/multiphysics) through WebAssembly with
// scalarLink of createFieldFrameLink, as field_scalar_link.rs does natively.
// All values must match exactly, those of a sine offset within 1e-14.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFieldFrameLink, createScalarFunctions } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const bytes = await readFile(path);
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const { scalarLink } = await createFieldFrameLink(bytes);
const { sine } = await createScalarFunctions(bytes);
const rows = (await readFile(new URL("field-scalar-link.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const kinds = [null, "temperature", "scalar"];
const frame = f => [...f.position, ...f.rotation];
const settings = ([link, a, b]) => ({ first: { kind: kinds[a], state: 1.5, stateDt: 2.25 },
    second: link === 1 ? null : { kind: kinds[b], state: -0.75, stateDt: 0.5 },
    offset: 0.375, rate: -1.25, time: 0.7, c: 3, cVel: 5, factor: 2, rateFactor: 3, reaction: 0.625, previousReaction: -8 });
let compared = 0;
for (const row of rows.filter(r => r[0] < 10)) {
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
// The solver exchange with a sine offset: the class adds the loads to R = (1, 2, 3, 4) at offsets 2 and 1.
const [value, rate] = sine(0.7, 0.5, 1.5, 0.25, 0.125);
for (const row of rows.filter(r => r[0] > 10)) {
    const s = { ...settings([row[0] - 10, row[1], row[2]]), offsetFunction: [value, rate], residualFactor: 2 };
    const l = scalarLink({ ...s, multiplier: 0.75 }, { compiledQuirks: true });
    const held = scalarLink({ ...s, first: { ...s.first, fixed: true }, multiplier: 0.75 });
    const d = scalarLink({ ...s, multiplier: 0.5, rightHandSide: 0.25, reactFactor: 3 });
    const at = ({ cqL: [a, b = 0] }) => [1, 2 + b, 3 + a, 4];
    const got = [l.numAffectedCoords, l.numConstraintsBilateral, l.violation, l.loadC, l.loadCt, 1, 2, 3, 4, ...at(l), ...at(held), 7, -1.5,
        d.descriptor.multiplier, d.descriptor.rightHandSide, 7, d.descriptor.multiplier, d.fetchedReaction, -d.fetchedReaction,
        row[0] === 11 ? -d.fetchedReaction : d.fetchedReaction, d.fetchedReactionOnNode2 ?? 0, 1, 0, value, d.fetchedReaction];
    const want = row.slice(3);
    assert.equal(got.length, want.length);
    got.forEach((g, i) => assert.ok(Math.abs(g - want[i]) <= 1e-14 * Math.max(1, Math.abs(want[i])), `${row.slice(0, 3)}[${i}]: ${g} instead of ${want[i]}`));
    assert.deepEqual(l.jacobian, row[0] === 11 ? [1] : [1, -1]);
    compared += got.length;
}
const base = settings(rows.find(r => r[0] === 2));
assert.equal(scalarLink({ ...base, first: { ...base.first, kind: "potential" } }).loadC, scalarLink(base).loadC);
assert.throws(() => scalarLink({ ...base, first: { kind: "vector", state: 0, stateDt: 0 } }));
assert.throws(() => scalarLink({ ...base, second: { kind: "scalar", state: NaN, stateDt: 0 } }));
assert.throws(() => scalarLink({ ...base, recoveryClamp: -1 }));
for (const offsetFunction of [[1], [NaN, 0], [1, 2, 3]]) assert.throws(() => scalarLink({ ...base, offsetFunction }));
for (const name of ["residualFactor", "multiplier", "rightHandSide", "reactFactor"])
    assert.throws(() => scalarLink({ ...base, [name]: Infinity }), undefined, name);
assert.throws(() => scalarLink({ ...base, multiplier: Number.MAX_VALUE, reactFactor: 2 }));
assert.throws(() => scalarLink({ ...base, time: Infinity }));
assert.throws(() => scalarLink({ ...base, c: Number.MAX_VALUE, cVel: Number.MAX_VALUE }));
assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`field-scalar-link: ${compared} values equal through WebAssembly`);
