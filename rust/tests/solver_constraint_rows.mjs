// Replays solver-constraint-rows.csv (ChConstraintNgeneric, TwoGeneric, ThreeGeneric, TwoBodies, ThreeBBShaft,
// TwoGenericBoxed, TwoTuples, ContactNormal, ContactTangential, RollingNormal, RollingTangential) through
// createConstraintRows with the tolerances of solver_constraint_rows.rs: 1e-14 relative to max(1, |value|) for the
// products, exact for projections, flags, counts and paste coordinates. Then the C++ archives and refused inputs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createConstraintRows } from "../web/chrono.mjs";

const TOLERANCE = 1e-14;
const N = 27;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const table = (await readFile(process.argv[3] ?? here("solver-constraint-rows.csv"), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const lines = kind => table.filter(l => l[0] === kind);
const archive = async c => readFile(here(`solver-constraint-rows-${c}.json`), "utf8");
const canonical = text => JSON.stringify(sortKeys(JSON.parse(text)));
function sortKeys(v) {
    if (Array.isArray(v)) return v.map(sortKeys);
    if (v && typeof v === "object") return Object.fromEntries(Object.keys(v).sort().map(k => [k, sortKeys(v[k])]));
    return v;
}

async function scene() {
    const set = await createConstraintRows(module);
    const blocks = [
        set.addBlock({ kind: "generic", dof: 3, mass: [4, 1, 0.5, 1, 3, 0.2, 0.5, 0.2, 2], inverseMass: lines(0)[0].slice(1) }),
        set.addBlock({ kind: "body", mass: 2.5, inertia: [[0.3, 0.01, 0.02], [0.01, 0.4, 0.03], [0.02, 0.03, 0.5]] }),
        set.addBlock({ kind: "body", mass: 1.5, inertia: [[0.2, -0.02, 0], [-0.02, 0.25, 0.01], [0, 0.01, 0.3]] }),
        set.addBlock({ kind: "shaft", inertia: 0.8 }),
        set.addBlock({ kind: "node", mass: 3 }),
        set.addBlock({ kind: "diagonal", dof: 2, mass: [1.5, 0.7] }),
        set.addBlock({ kind: "body", mass: 4, disabled: true }),
    ];
    let offset = 0;
    for (const b of blocks) {
        b.setOffset(offset);
        offset += b.dof();
    }
    return { set, blocks };
}
const resetStates = blocks => {
    for (const b of blocks) {
        const start = b.offset();
        b.setState(Array.from({ length: b.dof() }, (_, j) => 0.1 * ((7 * (start + j)) % 11) - 0.45));
    }
};

const { set, blocks } = await scene();
const generic = (name, list) => {
    const r = set.addRow(name);
    r.setVariables(list);
    return r;
};
const tuples = (name, a, b) => {
    const r = set.addRow(name);
    r.setTuples(a, b);
    return r;
};
const boxed = generic("TwoGenericBoxed", [4, 5]);
boxed.setBoxedMinMax(-0.3, 0.2);
const rows = [
    generic("Ngeneric", [0, 1, 3, 4, 5, 6]), generic("TwoGeneric", [0, 5]), generic("ThreeGeneric", [1, 3, 4]),
    generic("TwoBodies", [1, 6]), generic("ThreeBBShaft", [1, 2, 3]), boxed,
    tuples("TwoTuples", [2], [4, 3]), tuples("ContactNormal", [1], [0, 4, 5]),
    tuples("ContactTangential", [1, 2], [3]), tuples("RollingNormal", [0], [6]),
    tuples("RollingTangential", [2, 3, 5], [4]),
];
let worst = 0;
let samples = 0;
const reference = lines(1);
for (const [c, row] of rows.entries()) {
    const sides = row.variables().length;
    for (let p = 0; p < sides; p++) {
        const n = row.jacobian(p).length;
        row.setJacobian(p, Array.from({ length: n }, (_, j) => Math.cos(1.3 * c + 0.7 * p + 0.31 * j)));
    }
    row.setRightHandSide(0.05 * c - 0.1);
    row.setLagrangeMultiplier(0.3 - 0.11 * c);
    if (c % 2) row.setComplianceTerm(1e-3 * (c + 1));
    resetStates(blocks);
    row.updateAuxiliary();
    const out = [1, c, constraintClass(row), row.schurComplement(), row.jacobianTimesState(), row.computeResidual()];
    assert.equal(row.residual(), out[5]);
    out.push(row.addJacobianTimesVectorInto(0.25, Array.from({ length: N }, (_, i) => 0.02 * i - 0.2)));
    for (let p = 0; p < sides; p++) out.push(...row.eq(p));
    out.push(...row.addJacobianTransposedTimesScalarInto(Array.from({ length: N }, (_, i) => 0.01 * i), -1.3));
    row.incrementState(0.4);
    for (const b of blocks) out.push(...b.state());
    for (const [code, options] of [["pasteJacobianInto", { rows: 8, columns: 32, startRow: 2, startColumn: 3 }],
        ["pasteJacobianTransposedInto", { rows: 32, columns: 8, startRow: 3, startColumn: 2 }]]) {
        const list = row[code](options);
        out.push(list.length, ...list.flat());
    }
    const expected = reference[c];
    assert.equal(out.length, expected.length, `row ${c} length`);
    out.forEach((v, k) => {
        const e = Math.abs(v - expected[k]) / Math.max(1, Math.abs(expected[k]));
        assert.ok(e <= TOLERANCE, `row ${c}[${k}]: ${v} vs ${expected[k]}`);
        worst = Math.max(worst, e);
    });
    samples += out.length;
    for (const line of lines(2).filter(l => l[1] === c)) {
        row.setMode(["FREE", "LOCK", "UNILATERAL", "FRICTION"][line[2]]);
        row.setLagrangeMultiplier(line[3]);
        row.project();
        assert.deepEqual([row.lagrangeMultiplier(), row.violation(-0.2), row.violation(0.3)], line.slice(4, 7));
        samples += 3;
    }
    row.setMode("UNILATERAL");
    row.setRedundant(c % 3 === 0);
    row.setBroken(c % 4 === 1);
    row.setDisabled(c % 5 === 2);
    const copyLine = lines(6).find(l => l[1] === c);
    if (copyLine) {
        const copy = set.addRow(row.className());
        copy.assignFrom(row);
        const got = [row.sameFlags(copy), copy.isValid(), copy.isDisabled(), copy.isRedundant(), copy.isBroken(),
            copy.isActive()].map(Number);
        got.push(["FREE", "LOCK", "UNILATERAL", "FRICTION"].indexOf(copy.mode()));
        assert.deepEqual(got, copyLine.slice(2));
    }
    const text = await archive(c);
    assert.equal(row.archiveJSON(), canonical(text), `row ${c} archive`);
    const back = set.addRow(row.className());
    back.readArchive(text);
    assert.equal(back.archiveJSON(), row.archiveJSON());
}
function constraintClass(row) {
    return ["Ngeneric", "TwoGeneric", "ThreeGeneric", "TwoBodies", "ThreeBBShaft", "TwoGenericBoxed", "TwoTuples",
        "ContactNormal", "ContactTangential", "RollingNormal", "RollingTangential"]
        .indexOf(row.className().replace("ChConstraint", ""));
}

// Cone projections.
for (const line of lines(3)) {
    const cone = await createConstraintRows(module);
    const [n, u, v] = [cone.addRow("ContactNormal"), cone.addRow("ContactTangential"), cone.addRow("ContactTangential")];
    n.setFrictionCohesion(line[1], line[2]);
    [n, u, v].forEach((r, k) => r.setLagrangeMultiplier(line[3 + k]));
    n.setLinks([u.index, v.index]);
    assert.deepEqual(n.links(), [u.index, v.index, null]);
    n.projectRows();
    assert.deepEqual([n, u, v].map(r => r.lagrangeMultiplier()), line.slice(6));
}
for (const line of lines(4)) {
    const cone = await createConstraintRows(module);
    const [s, u, v, n] = [cone.addRow("RollingNormal"), cone.addRow("RollingTangential"),
        cone.addRow("RollingTangential"), cone.addRow("ContactNormal")];
    s.setRollingSpinning(line[1], line[2]);
    [n, s, u, v].forEach((r, k) => r.setLagrangeMultiplier(line[3 + k]));
    s.setLinks([u.index, v.index, n.index]);
    assert.deepEqual(s.links(), [u.index, v.index, n.index]);
    s.projectRows();
    assert.deepEqual([n, s, u, v].map(r => r.lagrangeMultiplier()), line.slice(7));
}
// Defaults.
for (const line of lines(5)) {
    const fresh = await createConstraintRows(module);
    const r = fresh.addRow(["Ngeneric", "TwoGeneric", "ThreeGeneric", "TwoBodies", "ThreeBBShaft", "TwoGenericBoxed",
        "TwoTuples", "ContactNormal", "ContactTangential", "RollingNormal", "RollingTangential"][line[1]]);
    const got = [["FREE", "LOCK", "UNILATERAL", "FRICTION"].indexOf(r.mode()), +r.isValid(), +r.isActive(), +r.isLinear()];
    assert.deepEqual(got, line.slice(2, 6));
    if (line.length > 6) assert.deepEqual(r.boxedMinMax(), line.slice(6));
}

// Row settings that C++ stores verbatim.
const settings = set.addRow("TwoGeneric");
settings.setOffset(7);
settings.setSchurComplement(3.5);
assert.deepEqual([settings.offset(), settings.schurComplement()], [7, 3.5]);
settings.setVariables([1, 2]);
assert.deepEqual(settings.variables(), [1, 2]);
settings.setJacobian(0, new Float64Array(set.block(1).dof()).fill(0.5));
assert.ok(settings.jacobian(0).every(v => v === 0.5));
settings.updateAuxiliary();
assert.ok(settings.schurComplement() !== 3.5 && settings.eq(0).length === set.block(1).dof());

// Refused inputs leave the rows as they were.
const shaftRow = set.addRow("ThreeBBShaft");
assert.throws(() => shaftRow.setVariables([1, 3, 3]));
assert.throws(() => shaftRow.setVariables([1, 2, 99]));
assert.throws(() => shaftRow.setTuples([1], [2]));
assert.equal(shaftRow.isValid(), false);
shaftRow.setVariables([1, 2, 3]);
assert.throws(() => shaftRow.setJacobian(2, [1, 2]));
assert.throws(() => shaftRow.setJacobian(0, [1, 2, 3, 4, 5, NaN]));
assert.throws(() => shaftRow.setBoxedMinMax(0, 1));
assert.throws(() => boxed.setBoxedMinMax(1, 0));
assert.deepEqual(boxed.boxedMinMax(), [-0.3, 0.2]);
assert.throws(() => shaftRow.setComplianceTerm(-1));
assert.throws(() => shaftRow.setMode("SIDEWAYS"));
assert.throws(() => shaftRow.setLinks([0, 1]));
assert.throws(() => shaftRow.readArchive("{}"));
assert.throws(() => shaftRow.addJacobianTimesVectorInto(0, [1, 2]));
assert.throws(() => shaftRow.pasteJacobianInto({ rows: 2, columns: 2 }));
assert.throws(() => set.addRow("Bogus"));
assert.throws(() => set.addBlock({ kind: "generic", dof: 0 }));
assert.throws(() => rows[0].assignFrom(rows[1]));
const unset = set.addRow("TwoGeneric");
assert.throws(() => unset.updateAuxiliary());
shaftRow.setVariables([null, 2, 3]);
assert.equal(shaftRow.isValid(), false);
assert.deepEqual(shaftRow.variables(), [1, 2, 3]);
console.log(`solver_constraint_rows.mjs: ${samples} values, largest relative error ${worst}`);
