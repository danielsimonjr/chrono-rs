// ChJoint through Wasm: the replay of link_joint.rs on the same compiled rows (link-joint.csv), the documented axes of the
// force, the elements behind the interface, rejection of bad input with the joint unchanged, and the memory. Tolerance as
// link_joint.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createJoint } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 5e-13;
const TYPES = ["lock", "spherical", "revolute", "prismatic", "cylindrical", "universal", "point-line", "point-plane"];
const DATA = ["kLin", "dLin", "kRot", "dRot", "kLinDof", "dLinDof", "kRotDof", "dRotDof"];
const cases = [];
for (const line of (await readFile(new URL("link-joint.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), row = v.slice(2);
    if (v[0] === 0) cases.push({ input: row, rows: [] }); else cases.at(-1).rows.push(row);
}
assert.ok(cases.length === 12 && cases.every(c => c.rows.length === 6));
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const body = v => ({ ...frame(v), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13) });
const bodies = row => [body(row.slice(1, 14)), body(row.slice(14, 27))];
const rotate = ([w, x, y, z], v) => {
    const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const t = cross([x, y, z], v).map(c => 2 * c), u = cross([x, y, z], t);
    return v.map((c, i) => c + w * t[i] + u[i]);
};

function make(v, row, options = {}) {
    const [body1, body2] = bodies(row);
    const bushing = v[1] === 1 ? Object.fromEntries(DATA.map((k, i) => [k, v[2 + i]])) : undefined;
    return createJoint(source, { type: TYPES[v[0]], body1, body2, frame: frame(v.slice(10)), bushing, ...options });
}
function step(joint, row) {
    joint.update(0.1 * row[0], ...bodies(row));
    const c = joint.getConstraintViolation(), l = c.map((_, j) => 20 * (j + 0.5) * (row[0] % 3 === 0 ? -1 : 1));
    if (joint.isKinematic()) joint.scatterReactions(l); else assert.throws(() => joint.scatterReactions(l));
    return [Number(joint.isKinematic()), ...joint.getPos(), ...joint.getForce(), ...c];
}

let worst = 0;
for (const [c, { input, rows }] of cases.entries()) {
    const joint = await make(input, rows[0], { compiledQuirks: true, tag: 7 });
    assert.deepEqual([joint.getTypeString(), joint.getTag(), joint.getCompiledQuirks()], [TYPES[input[0]], 7, true]);
    for (const row of rows) {
        const got = step(joint, row), want = row.slice(27);
        assert.equal(got.length, want.length);
        got.forEach((g, i) => {
            const e = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
            assert.ok(e <= TOL, `case ${c} step ${row[0]} column ${i}: ${g} against ${want[i]}`);
            worst = Math.max(worst, e);
        });
        // By default the force is in the axes of body 2: turned to world axes, the load of the rows on that body.
        if (!joint.isKinematic()) continue;
        joint.setCompiledQuirks(false);
        const load = [0, 1, 2].map(i => joint.getAsLink().reduce((s, r) => s + r.multiplier * r.cq2[i], 0));
        rotate(bodies(row)[1].rotation, joint.getForce()).forEach((f, i) => assert.ok(Math.abs(f - load[i]) < 1e-11));
        joint.setCompiledQuirks(true);
    }
    if (input[1] === 1) {
        // Free directions: rotation Z of a revolute, X and Y of a universal, all of a spherical joint.
        const free = { lock: [], spherical: [3, 4, 5], revolute: [5], universal: [3, 4] }[TYPES[input[0]]];
        const diagonal = (lin, rot, dof) => [0, 1, 2, 3, 4, 5].map(i => free.includes(i) ? dof : i < 3 ? lin : rot);
        assert.deepEqual(joint.getAsBushing(), { stiffness: diagonal(700, 90, 2), damping: diagonal(11, 3, 0.5) });
        assert.equal(joint.getAsLink(), null);
    } else {
        assert.equal(joint.getAsBushing(), null);
        assert.equal(joint.getAsLink().length, joint.getConstraintViolation().length);
    }
}

// Rejected input leaves the joint unchanged.
const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const base = { body1: still, body2: still, frame: still };
{
    const joint = await make(cases[2].input, cases[2].rows[1]);
    joint.scatterReactions([1, 2, 3, 4, 5]);
    const all = () => [joint.getTag(), joint.getPos(), joint.getForce(), joint.getAsLink(), joint.getConstraintViolation()];
    const before = all();
    for (const bad of [null, { ...still, rotation: [2, 0, 0, 0] }, { ...still, velocity: [NaN, 0, 0] }])
        assert.throws(() => joint.update(0, still, bad));
    assert.throws(() => joint.update(NaN, still, still));
    for (const bad of [[1], [1, 2, 3, 4, NaN], Array(7).fill(1), 2]) assert.throws(() => joint.scatterReactions(bad));
    for (const bad of [0.5, 2 ** 31, NaN, "1"]) assert.throws(() => joint.setTag(bad));
    assert.throws(() => joint.setCompiledQuirks(1));
    assert.deepEqual(all(), before);
    for (const bad of [{ type: "weld" }, { type: "lock", frame: { ...still, rotation: [2, 0, 0, 0] } },
        { type: "prismatic", bushing: { kLin: 1 } }, { type: "lock", bushing: { k: 1 } }, { type: "lock", bushing: { kLin: NaN } },
        { type: "lock", bushing: null }, { type: "lock", compiledQuirks: 1 }, { type: "lock", tag: 0.5 }])
        await assert.rejects(createJoint(source, { ...base, ...bad }));
    // Data left out is zero, as in BushingData().
    const soft = await createJoint(source, { ...base, type: "lock", bushing: {} });
    assert.deepEqual(soft.getAsBushing(), { stiffness: Array(6).fill(0), damping: Array(6).fill(0) });
}

const { instantiate } = WebAssembly;
let raw;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    raw = instance.exports;
    return instance;
};
const measured = await make(cases[0].input, cases[0].rows[0]);
WebAssembly.instantiate = instantiate;
for (const row of cases[0].rows) step(measured, row);
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link joint: ${cases.length} cases, worst ${worst.toExponential(2)}, memory ${(memory / 2 ** 20).toFixed(1)} MiB`);
