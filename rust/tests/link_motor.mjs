// The six motors between two bodies through Wasm: the replay of link_motor.rs on the same compiled rows (link-motor.csv), the
// documented angles and constraints, rejection of bad input with the motor unchanged, the archive and the memory. Tolerance
// as link_motor.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkMotor } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 5e-13;
const KINDS = ["rotation-angle", "rotation-speed", "rotation-torque", "linear-position", "linear-speed", "linear-force"];
const cases = [];
for (const line of (await readFile(new URL("link-motor.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), row = v.slice(2);
    if (v[0] === 0) cases.push({ input: row, rows: [] }); else cases.at(-1).rows.push(row);
}
assert.ok(cases.length === 16 && cases.every(c => c.rows.length === 9));
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const body = v => ({ ...frame(v), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13), acceleration: v.slice(13, 16),
    angularAcceleration: v.slice(16, 19) });
const bodies = row => [body(row.slice(3, 22)), body(row.slice(22, 41))];
const law = ([kind, a, b, c, d]) => [{ kind: "constant", value: a }, { kind: "ramp", intercept: a, slope: b },
    { kind: "sine", amplitude: a, frequencyHz: b, phase: c, shift: d }][kind];

async function make(v, row, compiledQuirks) {
    const kind = KINDS[v[0]], axes = v[0] < 3 ? ["x", "y", "z", "rx", "ry"] : ["x", "y", "rx", "ry", "rz"];
    const constraint = axes.filter((_, i) => v[1 + i] === 1);
    const options = { kind, law: law(v.slice(8, 13)), constraint, tangentStiffness: true, compiledQuirks };
    if (v[0] % 3 !== 2) options.offset = v[6];
    if (v[0] % 3 === 1) options.avoidDrift = v[7] === 1;
    const link = await createLinkMotor(source, options);
    assert.deepEqual(link.getFunction(), options.law);
    assert.deepEqual([link.getConstraint(), link.getOffset(), link.getAvoidDrift()], [constraint, v[6], v[7] === 1]);
    link.initialize(...bodies(row), frame(v.slice(13)), frame(v.slice(20)), { local: true });
    return link;
}

function step(link, k, row, rotation) {
    link.setDisabled(row[1] === 1);
    const states = link.getNumCoordsPosLevel();
    if (states) link.setHidden(row[2]); else assert.throws(() => link.setHidden(row[2]));
    link.update(row[0], ...bodies(row));
    const n = link.getNumConstraints(), l = Array.from({ length: n }, (_, j) => 20 * (j + 0.5) * (k % 3 === 0 ? -1 : 1));
    link.scatterReactions(l);
    const v = [link.getPosition(), link.getPositionDt(), link.getPositionDt2(), link.getLoad(),
        rotation ? link.getAngleWrapped() : 0, rotation ? link.getNumTurns() : 0, states];
    for (const w of [link.getReaction1(), link.getReaction2()]) v.push(...w.force, ...w.torque);
    const all = link.loads(l, { cF: 2 });
    v.push(...all.residualF, all.hiddenLoad, n);
    const rows = link.rows();
    assert.equal(rows.length, n);
    for (let j = 0; j < n; j++) {
        const unit = l.map((_, i) => Number(i === j)), free = link.loads(unit, { c: 2, cCt: 2 });
        const clamped = link.loads(unit, { c: 2, recoveryClamp: 0.1 });
        v.push(rows[j].violation, free.constraintC[j], clamped.constraintC[j], free.constraintCt[j], ...free.residualCqL);
        assert.deepEqual([...rows[j].cq1, ...rows[j].cq2].map(x => x + 0), free.residualCqL.map(x => x + 0));
        assert.equal(rows[j].multiplier, l[j]);
    }
    const k12 = link.loadKRM(1.5);
    if (k12) v.push(...k12.flat());
    return v;
}

let worst = 0;
for (const [c, { input, rows }] of cases.entries()) {
    const link = await make(input, rows[0], true);
    for (const [k, row] of rows.entries()) {
        const got = step(link, k, row, input[0] < 3), want = row.slice(41);
        assert.equal(got.length, want.length);
        got.forEach((g, i) => {
            const e = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
            assert.ok(e <= TOL, `case ${c} step ${k} column ${i}: ${g} against ${want[i]}`);
            worst = Math.max(worst, e);
        });
    }
}

// Named spindles and guides; the documented range of the wrapped angle against the compiled one, past half a turn.
const still = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
{
    const turn = await createLinkMotor(source, { kind: "rotation-speed", law: { kind: "constant", value: 2 } });
    for (const [name, held] of Object.entries({ free: [], revolute: ["x", "y", "z", "rx", "ry"],
        cylindrical: ["x", "y", "rx", "ry"], oldham: ["rx", "ry"] })) {
        turn.setConstraint(name);
        assert.deepEqual([turn.getConstraint(), turn.getNumConstraints()], [held, held.length + 1]);
    }
    turn.initialize(still, still, still);
    for (const a of [1.5, 3, 4.5]) turn.update(0, { position: [0, 0, 0], rotation: [Math.cos(a / 2), 0, 0, Math.sin(a / 2)] }, still);
    assert.ok(Math.abs(turn.getAngleWrapped() - (4.5 - 2 * Math.PI)) < 1e-14 && Math.abs(turn.saveInternalState() - 4.5) < 1e-14);
    turn.setCompiledQuirks(true);
    assert.ok(turn.getCompiledQuirks() && Math.abs(turn.getAngleWrapped() - 4.5) < 1e-14);
    turn.loadInternalState(4.5 + 4 * Math.PI);
    assert.equal(turn.getNumTurns(), 2);
    // The hidden variable gains the speed; the solve gives new rates without a new angle.
    turn.advance(0.25);
    assert.deepEqual([turn.getHidden(), turn.getHiddenRate()], [0.5, 0]);
    turn.scatterAcceleration({ ...still, angularVelocity: [0, 0, 3], angularAcceleration: [0, 0, 4] }, still);
    assert.deepEqual([turn.getPositionDt(), turn.getPositionDt2(), turn.getHiddenRate()], [3, 4, 2]);
    assert.equal(turn.saveInternalState(), 4.5 + 4 * Math.PI);
    const slide = await createLinkMotor(source, { kind: "linear-force" });
    assert.deepEqual(slide.getFunction(), { kind: "constant", value: 0 });
    // The compiled linear motors keep their rates in a solve.
    for (const [compiled, rates] of [[true, [0, 0]], [false, [3, 4]]]) {
        slide.setCompiledQuirks(compiled);
        slide.initialize(still, still, still);
        slide.update(0, still, still);
        slide.scatterAcceleration({ ...still, velocity: [0, 0, 3], acceleration: [0, 0, 4] }, still);
        assert.deepEqual([slide.getPositionDt(), slide.getPositionDt2()], rates);
    }
    for (const [name, held] of Object.entries({ free: [], prismatic: ["x", "y", "rx", "ry", "rz"], spherical: ["x", "y"] })) {
        slide.setConstraint(name);
        assert.deepEqual([slide.getConstraint(), slide.getNumConstraints()], [held, held.length]);
    }
    for (const call of ["getAngleWrapped", "getNumTurns", "saveInternalState"]) assert.throws(() => slide[call]());
    for (const call of ["setOffset", "loadInternalState", "advance"]) assert.throws(() => slide[call](1));
    assert.throws(() => slide.setAvoidDrift(false));
    assert.throws(() => slide.setConstraint("revolute"));
    assert.throws(() => slide.restore(turn.checkpoint()));
    assert.equal(slide.getConstraint().length, 2);
}

// Rejected input leaves the motor unchanged.
{
    const link = await make(cases[3].input, cases[3].rows[1], false);
    link.scatterReactions([1, 2, 3, 4, 5, 6]);
    const all = () => [link.rows(), link.checkpoint(), link.getFunction(), link.getHidden(), link.getPosition()];
    const before = all();
    for (const bad of [null, { ...still, rotation: [2, 0, 0, 0] }, { ...still, acceleration: [NaN, 0, 0] }]) {
        assert.throws(() => link.update(0, still, bad));
        assert.throws(() => link.scatterAcceleration(bad, still));
        assert.throws(() => link.initialize(bad, still, still));
    }
    assert.throws(() => link.initialize(still, still, still, { ...still, rotation: [2, 0, 0, 0] }));
    assert.throws(() => link.initialize(still, still, still, still, { local: 1 }));
    assert.throws(() => link.update(NaN, still, still));
    for (const bad of [[1], [1, 2, 3, 4, 5, NaN], Array(7).fill(1), 1]) {
        assert.throws(() => link.scatterReactions(bad));
        assert.throws(() => link.loads(bad));
    }
    assert.throws(() => link.loads([1, 2, 3, 4, 5, 6], { cF: NaN }));
    assert.throws(() => link.loadKRM(Infinity));
    for (const bad of [["rz"], ["x", "x"], "prismatic", "toString", 3]) assert.throws(() => link.setConstraint(bad));
    for (const bad of [{ kind: "constant", value: NaN }, { kind: "none" }, null]) assert.throws(() => link.setFunction(bad));
    for (const call of ["setOffset", "setHidden", "advance", "loadInternalState"]) assert.throws(() => link[call](NaN));
    for (const call of ["setAvoidDrift", "setDisabled", "setCompiledQuirks", "setUseTangentStiffness"])
        assert.throws(() => link[call](1));
    const damaged = link.checkpoint();
    damaged[damaged.length >> 1] ^= 1;
    for (const bad of [damaged, new Uint8Array(4096), new Uint8Array(4097), []]) assert.throws(() => link.restore(bad));
    assert.deepEqual(all(), before);
    for (const bad of [{ kind: "motor" }, { kind: "linear-force", offset: 1 }, { kind: "rotation-angle", avoidDrift: false },
        { kind: "rotation-angle", constraint: "spherical" }, { kind: "rotation-angle", compiledQuirks: 1 }])
        await assert.rejects(createLinkMotor(source, bad));
}

// ArchiveOut and ArchiveIn: a restored motor goes on with the same bits.
for (const { input, rows } of cases) {
    const link = await make(input, rows[0], false), restored = await createLinkMotor(source, { kind: KINDS[input[0]] });
    for (const k of [1, 2, 3, 4, 5]) step(link, k, rows[k], input[0] < 3);
    restored.restore(link.checkpoint());
    assert.deepEqual(restored.checkpoint(), link.checkpoint());
    for (const k of [6, 7, 8]) assert.deepEqual(step(restored, k, rows[k], input[0] < 3), step(link, k, rows[k], input[0] < 3));
    assert.equal(restored.isDisabled(), true);
}

// The memory of an instance after a full run and the largest archive that it reads, refused.
const { instantiate } = WebAssembly;
let raw;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    raw = instance.exports;
    return instance;
};
const measured = await make(cases[3].input, cases[3].rows[0], false);
WebAssembly.instantiate = instantiate;
for (const [k, row] of cases[3].rows.entries()) step(measured, k, row, true);
assert.throws(() => measured.restore(new Uint8Array(4096)));
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link motor: ${cases.length} cases, worst ${worst.toExponential(2)}, memory ${(memory / 2 ** 20).toFixed(1)} MiB`);
