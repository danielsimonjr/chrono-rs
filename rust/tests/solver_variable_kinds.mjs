// Replays solver-variable-kinds.csv (ChVariablesBodyOwnMass, ChVariablesBodySharedMass, ChVariablesNode,
// ChVariablesShaft) through createVariables and createSharedBodyMass with the tolerance of solver_variable_kinds.rs
// (1 ulp), the C++ archives and the refused inputs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVariables, createSharedBodyMass, createSparseMatrix } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const here = name => new URL(name, import.meta.url);
const table = (await readFile(process.argv[3] ?? here("solver-variable-kinds.csv"), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 13);
const archive = async id => readFile(here(`solver-variable-kinds-${id}.json`), "utf8");
const canonical = text => JSON.stringify(sortKeys(JSON.parse(text)));
function sortKeys(v) {
    if (Array.isArray(v)) return v.map(sortKeys);
    if (v && typeof v === "object") return Object.fromEntries(Object.keys(v).sort().map(k => [k, sortKeys(v[k])]));
    return v;
}
const inertia = s => [2 * s, 0.3, -0.1, 0.3, 3 * s, 0.2, -0.1, 0.2, 4 * s];

async function products(v, out) {
    const n = v.dof;
    const x = Array.from({ length: n }, (_, i) => 0.3 * i - 0.7);
    const r = Array.from({ length: n }, (_, i) => 0.1 * i);
    const big = Array.from({ length: 10 }, (_, k) => 0.05 * k * k - 0.4 * k + 1);
    const g = Array.from({ length: 10 }, (_, k) => 0.2 - 0.03 * k);
    out.push(...v.inverseTimes(x), ...v.addMassTimes(r, x), ...v.addMassTimesInto(g, big, -1.75),
        ...v.addMassDiagonalInto(g, -1.75));
    const m = await createSparseMatrix(module, { rows: 12, columns: 12 });
    v.pasteMassInto(m, 1, 2, -1.75);
    const entries = m.entries().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    out.push(entries.length, ...entries.flatMap(e => e.slice(0, 3)));
    return out;
}
const body = (id, kind, v) => products(v, [id, kind, v.dof, v.offset(), v.bodyMass(), ...v.bodyInertia(), ...v.bodyInverseInertia()]);
const head = (id, kind, v, getters) => products(v, [id, kind, v.dof, v.offset(), ...getters]);

const rows = [];
const v0 = await createVariables(module, { kind: "body" });
rows.push(await body(0, 0, v0));
const w1 = await createVariables(module, { kind: "body" });
w1.setBodyMass(2.5);
w1.setBodyInertia(inertia(1));
w1.setOffset(2);
w1.setDisabled(true);
rows.push(await body(1, 0, w1));
const z = await createVariables(module, { kind: "body" });
z.setBodyMass(0);
z.setOffset(1);
rows.push(await body(2, 0, z));
const a3 = await createVariables(module, { kind: "body" });
a3.assignFrom(w1);
rows.push(await body(3, 0, a3));

const shared = await createSharedBodyMass(module);
shared.setMass(3);
shared.setInertia(inertia(2));
const s4 = await createVariables(module, { kind: "sharedBody" });
const s5 = await createVariables(module, { kind: "sharedBody" });
s4.setSharedMass(shared);
s5.setSharedMass(shared);
s5.setOffset(4);
rows.push(await body(4, 1, s4), await body(5, 1, s5));
shared.setMass(5);
shared.setInertia(inertia(0.5));
rows.push(await body(6, 1, s4));
assert.equal(s5.bodyMass(), 5);
assert.equal(s5.sharedMass(), shared);
assert.equal(shared.inverseMass(), 0.2);
assert.deepEqual(Array.from(shared.inverseInertia()), Array.from(s4.bodyInverseInertia()));

const n7 = await createVariables(module, { kind: "node" });
rows.push(await head(7, 2, n7, [n7.nodeMass()]));
const n8 = await createVariables(module, { kind: "node" });
n8.setNodeMass(1.5);
n8.setOffset(3);
rows.push(await head(8, 2, n8, [n8.nodeMass()]));
const n9 = await createVariables(module, { kind: "node" });
n9.assignFrom(n8);
rows.push(await head(9, 2, n9, [n9.nodeMass()]));

const shaft = v => [v.shaftInertia(), v.shaftInverseInertia()];
const t10 = await createVariables(module, { kind: "shaft" });
rows.push(await head(10, 3, t10, shaft(t10)));
const t11 = await createVariables(module, { kind: "shaft" });
t11.setShaftInertia(0.4);
t11.setOffset(5);
rows.push(await head(11, 3, t11, shaft(t11)));
const t12 = await createVariables(module, { kind: "shaft" });
t12.assignFrom(t11, true);
rows.push(await head(12, 3, t12, shaft(t12)));

table.forEach((expected, i) => {
    assert.equal(rows[i].length, expected.length, `case ${i}`);
    expected.forEach((e, k) => {
        const error = Math.abs(e - rows[i][k]) / Math.max(1, Math.abs(e));
        assert.ok(error <= Number.EPSILON, `case ${i} column ${k}: ${rows[i][k]} and ${e}`);
    });
});

// Archives of C++: the same records, and each reads back into a new block.
for (const [id, v, kind] of [[0, v0, "body"], [1, w1, "body"], [5, s5, "sharedBody"], [8, n8, "node"], [11, t11, "shaft"]]) {
    const text = await archive(id);
    assert.equal(canonical(v.archiveJSON()), canonical(text), `case ${id}`);
    const fresh = await createVariables(module, { kind });
    fresh.readArchive(text);
    assert.equal(fresh.offset(), v.offset());
    if (kind === "sharedBody") assert.equal(fresh.bodyMass(), 5);
    else assert.deepEqual(fresh.mass(), v.mass());
}
assert.equal(canonical(shared.archiveJSON("shared")), canonical(await archive(6)));
const restored = await createSharedBodyMass(module);
restored.readArchive(await archive(6));
assert.equal(restored.mass(), 5);
assert.deepEqual(Array.from(restored.inertia()), [1, 0, 0, 0, 1, 0, 0, 0, 1]);

// Refused inputs leave each block unchanged.
const before = [w1.bodyMass(), ...w1.bodyInertia(), ...w1.mass()];
for (const bad of [
    () => w1.setBodyInertia([1, 2, 3, 2, 4, 6, 0, 0, 1]),
    () => w1.setBodyMass(Infinity),
    () => w1.setNodeMass(2),
    () => w1.setShaftInertia(2),
    () => w1.setMass(new Array(36).fill(1)),
    () => w1.assignFrom(n8),
    () => w1.readArchive("x".repeat(5000)),
]) assert.throws(bad);
await assert.rejects((async () => w1.readArchive(await archive(8)))());
const small = await createSparseMatrix(module, { rows: 6, columns: 6 });
assert.throws(() => w1.pasteMassInto(small, 0, 0, 1));
assert.equal(small.entries().length, 0);
assert.deepEqual([w1.bodyMass(), ...w1.bodyInertia(), ...w1.mass()], before);
assert.throws(() => shared.setMass(0));
assert.throws(() => shared.setInertia([0, 0, 0, 0, 0, 0, 0, 0, 0]));
assert.equal(s4.bodyMass(), 5);
assert.throws(() => t10.setShaftInertia(0));
assert.throws(() => t10.setUserData(1));
t10.setShaftIndex(3);
assert.equal(t10.shaftIndex(), 3);
n7.setUserData(7);
assert.equal(n7.userData(), 7);
t10.assignFrom(t11);
assert.equal(t10.shaftInverseInertia(), 2.5);
assert.equal(t10.shaftIndex(), null);
assert.equal(s4.className(), "ChVariablesBodySharedMass");
assert.equal((await t11.clone()).shaftInertia(), 0.4);
await assert.rejects(createVariables(module, { kind: "body", dof: 6 }));
await assert.rejects(createVariables(module, { kind: "plate" }));
console.log("solver_variable_kinds.mjs passed");
