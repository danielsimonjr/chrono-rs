// ChLinkMateGeneric, ChLinkMateRevolute and ChLinkMotionImposed through Wasm: the replay of link_mate.rs on the same compiled
// rows (link-mate.csv), the documented reactions, rejection of bad input with the joint unchanged, the archive and the
// memory. Tolerance, relative above one: 1e-12 (measured 5.0e-13, in the rate of the angle laws: a forward difference of
// step 1e-4 as in Chrono, which divides the rounding of the quaternion by the step; all other columns 6.4e-14).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkMate } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 1e-12, COORDS = ["x", "y", "z", "rx", "ry", "rz"];
async function readCases(file, count) {
    const cases = [];
    for (const line of (await readFile(new URL(file, import.meta.url), "utf8")).trim().split("\n")) {
        const v = line.split(",").map(Number), row = v.slice(2);
        if (v[0] === 0) cases.push({ input: row, rows: [] }); else cases.at(-1).rows.push(row);
    }
    assert.ok(cases.length === count && cases.every(c => c.rows.length === 8));
    return cases;
}
const cases = await readCases("link-mate.csv", 12);
const archived = await readCases("link-mate-archive.csv", 4);
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const flat = f => [...f.position, ...f.rotation];
const bodies = row => [frame(row.slice(2, 9)), frame(row.slice(9, 16))];
const zAxis = ([w, x, y, z]) => [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];

function motionOf(v) {
    const laws = [0, 1, 2, 3, 4, 5].map(i => {
        const [kind, a, b, c, d] = v.slice(1 + 5 * i, 6 + 5 * i);
        return [{ kind: "constant", value: a }, { kind: "ramp", intercept: a, slope: b },
            { kind: "sine", amplitude: a, frequencyHz: b, phase: c, shift: d }][kind];
    });
    return { position: laws.slice(0, 3), angles: laws.slice(3),
        sequence: ["euler-zxz", "cardan-zxy", "cardan-zyx", "cardan-xyz"][v[0]] };
}

async function make(v, row, compiledQuirks) {
    const [cls, form, flip] = [v[0], v[7], v[8]], [f1, f2] = [frame(v.slice(9, 16)), frame(v.slice(16, 23))];
    const constrain = COORDS.filter((_, i) => v[1 + i] === 1);
    const options = { tangentStiffness: true, compiledQuirks, flipped: flip === 1 };
    if (cls === 0) options.constrain = constrain;
    if (cls === 1) options.revolute = true;
    if (cls === 2) options.motion = motionOf(v.slice(23));
    const link = await createLinkMate(source, options);
    assert.deepEqual(link.getConstrainedCoords(), constrain);
    if (cls === 2) {
        const { position, angles, sequence } = options.motion;
        assert.deepEqual(link.getPositionFunction(), position);
        assert.deepEqual(link.getRotationFunction(), { angles, sequence });
    }
    if (form === 0) link.initialize(...bodies(row), f1);
    else if (form < 3) link.initialize(...bodies(row), f1, f2, { local: form === 1 });
    else link.initializePoints(...bodies(row), { point1: f1.position, point2: f2.position,
        direction1: zAxis(f1.rotation), direction2: zAxis(f2.rotation), local: form === 3 });
    if (flip === 2) link.setFlipped(true);
    assert.equal(link.isFlipped(), flip !== 0);
    return link;
}
const multipliers = (n, k) => Array.from({ length: n }, (_, j) => 20 * (j + 0.5) * (k % 3 === 0 ? -1 : 1));

function step(link, k, row) {
    link.setDisabled(row[1] === 1);
    link.update(row[0], ...bodies(row));
    const n = link.getNumConstraints(), l = multipliers(n, k);
    link.scatterReactions(l);
    const v = [n, ...flat(link.getFrame1Rel()), ...flat(link.getFrame2Rel()), ...flat(link.getFrame1Abs()),
        ...flat(link.getFrame2Abs()), ...flat(link.getVisualModelFrame()), ...flat(link.getFrameM2())];
    for (const w of [link.getReaction1(), link.getReaction2()]) v.push(...w.force, ...w.torque);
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
for (const [c, { input, rows }] of cases.concat(archived).entries()) {
    const link = await make(input, rows[0], input[0] !== 2 || c >= cases.length);
    for (const [k, row] of rows.entries()) {
        const got = step(link, k, row), want = row.slice(16);
        assert.equal(got.length, want.length);
        got.forEach((g, i) => {
            const e = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
            assert.ok(e <= TOL, `case ${c} step ${k} column ${i}: ${g} against ${want[i]}`);
            worst = Math.max(worst, e);
        });
    }
}

// The reaction on body 2 of an imposed motion acts in the moving frame, where frame 1 lies when the joint holds: a pure
// force. Before #671 the torque used the arm from frame 2.
const identity = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const still = [0, 0, 0].map(value => ({ kind: "constant", value }));
const lift = { position: [still[0], still[0], { kind: "constant", value: 2 }], angles: still };
for (const compiledQuirks of [false, true]) {
    const link = await createLinkMate(source, { motion: lift, compiledQuirks });
    link.initialize(identity, identity, identity);
    link.update(0, { position: [0, 0, 2], rotation: [1, 0, 0, 0] }, identity);
    assert.deepEqual(link.rows().map(r => r.violation), [0, 0, 0, 0, 0, 0]);
    link.scatterReactions([-3, 0, 0, 0, 0, 0]);
    const { force, torque } = link.getReaction2();
    assert.deepEqual([...force, ...torque].map(x => x + 0), [3, 0, 0, 0, compiledQuirks ? 6 : 0, 0]);
}

// A flipped mate holds opposed Z axes; the compiled Initialize with frames loses the choice.
for (const compiledQuirks of [false, true]) {
    const link = await createLinkMate(source, { revolute: true, flipped: true, compiledQuirks });
    link.initialize(identity, identity, identity, { position: [0, 0, 0], rotation: [0, 0, 1, 0] });
    link.update(0, identity, identity);
    assert.equal(link.isFlipped(), true);
    assert.deepEqual(link.getFrame1Rel().rotation.map(x => x + 0), compiledQuirks ? [1, 0, 0, 0] : [0, 0, 1, 0]);
}

// Rejected input leaves the joint unchanged.
{
    const link = await make(cases[8].input, cases[8].rows[1], false);
    link.scatterReactions([1, 2, 3, 4, 5, 6]);
    const all = () => [link.rows(), link.checkpoint(), link.getPositionFunction(), link.getRotationFunction()];
    const before = all();
    const wrong = { position: [0, 0, 0], rotation: [2, 0, 0, 0] };
    for (const bad of [wrong, null, { position: [NaN, 0, 0], rotation: [1, 0, 0, 0] }]) {
        assert.throws(() => link.update(0, identity, bad));
        assert.throws(() => link.initialize(identity, identity, bad));
        assert.throws(() => link.initialize(bad, identity, identity));
    }
    assert.throws(() => link.update(Infinity, identity, identity));
    assert.throws(() => link.initialize(identity, identity, identity, identity, { local: 1 }));
    const z = { point1: [0, 0, 0], point2: [0, 0, 0], direction1: [0, 0, 1], direction2: [0, 0, 1] };
    assert.throws(() => link.initializePoints(identity, identity, { ...z, direction2: [NaN, 0, 0] }));
    assert.throws(() => link.initializePoints(identity, identity, { ...z, point1: undefined }));
    for (const bad of [[1], [1, 2, 3, 4, 5, NaN], Array(7).fill(1), 1]) {
        assert.throws(() => link.scatterReactions(bad));
        assert.throws(() => link.loads(bad));
    }
    assert.throws(() => link.loads([1, 2, 3, 4, 5, 6], { cCt: NaN }));
    assert.throws(() => link.loadKRM(NaN));
    for (const bad of [["w"], ["x", "x"], "x"]) assert.throws(() => link.setConstrainedCoords(bad));
    for (const bad of [{}, { ...lift, angles: [] }, { ...lift, sequence: "xyz" }, { ...lift, other: 1 },
        { ...lift, position: [still[0], still[0], { kind: "sineStep", start: 0, end: 1, from: 0, to: 1 }] }])
        assert.throws(() => link.setMotion(bad));
    for (const set of ["setFlipped", "setDisabled", "setCompiledQuirks", "setUseTangentStiffness"])
        assert.throws(() => link[set](1));
    const damaged = link.checkpoint();
    damaged[damaged.length >> 1] ^= 1;
    for (const bad of [damaged, new Uint8Array(4096), new Uint8Array(4097), []]) assert.throws(() => link.restore(bad));
    assert.deepEqual(all(), before);
    link.setMotion(lift);
    assert.deepEqual(link.getPositionFunction(), lift.position);
    link.setConstrainedCoords(["z", "rx"]);
    assert.deepEqual([link.getConstrainedCoords(), link.getNumConstraints(), link.getCompiledQuirks()], [["z", "rx"], 2, false]);
    const mate = await createLinkMate(source);
    assert.throws(() => mate.setMotion(lift));
    assert.throws(() => mate.getPositionFunction());
    assert.equal(mate.loadKRM(), null);
    for (const bad of [{ constrain: ["q"] }, { revolute: true, constrain: ["x"] }, { revolute: 1 }, { motion: 3 }])
        await assert.rejects(createLinkMate(source, bad));
}

// ArchiveOut and ArchiveIn: a restored joint goes on with the same bits.
for (const { input, rows } of cases) {
    const link = await make(input, rows[0], false), restored = await createLinkMate(source);
    step(link, 3, rows[3]);
    restored.restore(link.checkpoint());
    assert.deepEqual(restored.checkpoint(), link.checkpoint());
    for (const k of [4, 5, 6, 7]) assert.deepEqual(step(restored, k, rows[k]), step(link, k, rows[k]));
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
const measured = await make(cases[8].input, cases[8].rows[0], false);
WebAssembly.instantiate = instantiate;
for (const [k, row] of cases[8].rows.entries()) step(measured, k, row);
assert.throws(() => measured.restore(new Uint8Array(4096)));
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link mate: ${cases.length} current and ${archived.length} archived cases, worst ${worst.toExponential(2)}, memory ${(memory / 2 ** 20).toFixed(1)} MiB`);
