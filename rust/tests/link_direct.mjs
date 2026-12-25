// ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational and ChLinkUniversal through Wasm: the replay of
// link_direct.rs on the same compiled rows (link-direct.csv), the documented reactions, rejection of bad input with the
// joint unchanged, the archive and the memory. Tolerance as link_direct.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { blankDistanceArchive, createDirectLink, writeDistanceArchive } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 1e-13, TYPES = ["revolute", "revoluteSpherical", "revoluteTranslational", "universal"];
const cases = [];
let blank;
for (const line of (await readFile(new URL("link-direct.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), row = v.slice(2);
    if (v[0] === 0) cases.push({ input: row, rows: [] }); else if (v[0] === 1) cases.at(-1).rows.push(row);
    else blank = v.slice(1);
}
assert.ok(cases.length === 12 && cases.every(c => c.rows.length === 8));
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const flat = f => [...f.position, ...f.rotation];
const turn = ([w, x, y, z], v) => {
    const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const t = cross([x, y, z], v).map(c => 2 * c), u = cross([x, y, z], t);
    return v.map((c, i) => c + w * t[i] + u[i]);
};
const close = (a, b, bound) => a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) < bound, `${a} against ${b}`));

function make(v, row, compiledQuirks) {
    const type = TYPES[v[0]], f1 = frame(v.slice(4, 11)), f2 = frame(v.slice(11, 18));
    const slides = v[0] === 1 || v[0] === 2;
    const options = { type, body1: frame(row.slice(2, 9)), body2: frame(row.slice(9, 16)), compiledQuirks };
    if (slides && v[2] === 0) options.distance = v[3];
    if (v[1] === 0) options.frame = f1;
    else {
        options.local = v[1] === 1;
        if (slides) Object.assign(options, { point1: f1.position, axis: turn(f1.rotation, [0, 0, 2]), point2: f2.position });
        else Object.assign(options, { frame1: f1, frame2: f2 });
        if (v[0] === 2)
            Object.assign(options, { directionX2: turn(f2.rotation, [2, 0, 0]), directionY2: turn(f2.rotation, [0, 2, 0]) });
    }
    return createDirectLink(source, options);
}
const multipliers = (n, k) => Array.from({ length: n }, (_, j) => 20 * (j + 0.5) * (k % 3 === 0 ? -1 : 1));

function step(link, row) {
    const zero = [0, 0, 0];
    link.setDisabled(row[1] === 1);
    link.update(frame(row.slice(2, 9)), frame(row.slice(9, 16)));
    const n = link.getNumConstraintsBilateral(), l = multipliers(n, row[0]);
    link.scatterReactions(l);
    const slides = link.getType().length > 9, guided = link.getType() === "revoluteTranslational";
    const v = [n, link.getNumAffectedCoords(), ...flat(link.getFrame1Rel()), ...flat(link.getFrame2Rel()),
        ...flat(link.getFrame1Abs()), ...flat(link.getFrame2Abs()), ...flat(link.getVisualModelFrame())];
    for (const w of [link.getReaction1(), link.getReaction2()]) v.push(...w.force, ...w.torque);
    v.push(link.getImposedDistance(), slides ? link.getCurrentDistance() : 0);
    for (const get of ["getPoint1Abs", "getPoint2Abs", "getDir1Abs"]) v.push(...(slides ? link[get]() : zero));
    for (const get of ["getDirX2Abs", "getDirY2Abs"]) v.push(...(guided ? link[get]() : zero));
    const violation = link.getConstraintViolation();
    for (let j = 0; j < n; j++) {
        const unit = l.map((_, i) => Number(i === j)), free = link.loads(unit, { c: 2 });
        const clamped = link.loads(unit, { c: 2, recoveryClamp: 0.1 });
        v.push(violation[j], free.constraintC[j] ?? 0, clamped.constraintC[j] ?? 0, ...free.residualCqL);
        if (row[1] === 0) {
            const r = link.rows()[j];
            assert.deepEqual([...r.cq1, ...r.cq2].map(x => x + 0), free.residualCqL.map(x => x + 0));
            assert.equal(r.multiplier, l[j]);
        }
    }
    return v;
}

let worst = 0;
for (const [c, { input, rows }] of cases.entries()) {
    const link = await make(input, rows[0], true);
    for (const [k, row] of rows.entries()) {
        const got = step(link, row), want = row.slice(16);
        assert.equal(got.length, want.length);
        got.forEach((g, i) => {
            // The compiled IntLoadResidual_CqL of the joints of points does not test IsActive; the assembly does.
            const w = row[1] === 1 && i >= 66 && (i - 66) % 15 > 2 ? 0 : want[i];
            const e = Math.abs(g - w) / Math.max(1, Math.abs(w));
            assert.ok(e <= TOL, `case ${c} step ${k} column ${i}: ${g} against ${w}`);
            worst = Math.max(worst, e);
        });
    }
}

// The factor of IntLoadResidual_CqL.
{
    const link = await make(cases[0].input, cases[0].rows[0], false), l = [1, 2, 3, 4, 5];
    const scaled = link.loads(l, { cCqL: -2.5 }).residualCqL;
    close(scaled, link.loads(l).residualCqL.map(x => -2.5 * x), 1e-12);
}

// The reaction of a revolute-translational joint: the load of its rows on body 1. Compiled: zero.
for (const compiled of [false, true]) {
    const { input, rows } = cases[6], link = await make(input, rows[0], compiled);
    link.scatterReactions([1, 2, 3, 4]);
    const f = link.getFrame1Abs().rotation, w = link.getReaction1();
    if (compiled) assert.deepEqual(w, { force: [0, 0, 0], torque: [0, 0, 0] });
    else close(turn(f, w.force), link.loads([1, 2, 3, 4]).residualCqL.slice(0, 3), 1e-14);
}

// Rejected input leaves the joint unchanged.
const identity = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
for (const c of [0, 3, 6, 9]) {
    const { input, rows } = cases[c], link = await make(input, rows[0], false);
    const n = link.getNumConstraintsBilateral(), l = multipliers(n, 1);
    link.scatterReactions(l);
    const all = () => [link.rows(), link.getReaction1(), link.checkpoint(), link.getDir1Rel(), link.getPoint1Rel(),
        link.getPoint2Rel(), link.getCompiledQuirks(), link.isDisabled()];
    const before = all();
    for (const bad of [{ position: [NaN, 0, 0], rotation: [1, 0, 0, 0] }, { position: [0, 0, 0], rotation: [2, 0, 0, 0] }, null]) {
        assert.throws(() => link.update(identity, bad));
        assert.throws(() => link.update(bad, identity));
    }
    for (const bad of [l.slice(1), [...l, 1], l.map(() => NaN), Array(6).fill(0), 3, []]) {
        assert.throws(() => link.scatterReactions(bad));
        assert.throws(() => link.loads(bad));
    }
    assert.throws(() => link.loads(l, { c: NaN }));
    assert.throws(() => link.loads(l, { recoveryClamp: -1 }));
    assert.throws(() => link.setDisabled(1));
    assert.throws(() => link.setCompiledQuirks("on"));
    const damaged = link.checkpoint();
    damaged[damaged.length >> 1] ^= 1;
    for (const bad of [damaged, new Uint8Array(4097), new Uint8Array(4096), []]) assert.throws(() => link.restore(bad));
    assert.deepEqual(all(), before);
}
const good = { type: "revoluteTranslational", body1: identity, body2: identity, point1: [0, 0, 0], axis: [0, 0, 1],
    point2: [1, 0, 0], directionX2: [1, 0, 0], directionY2: [0, 1, 0] };
assert.equal((await createDirectLink(source, good)).getImposedDistance(), 1);
for (const bad of [{ type: "weld" }, { body1: null }, { axis: [0, 0, 0] }, { directionY2: [0, 0, 0] }, { distance: NaN },
    { distance: "1" }, { local: 1 }, { point2: [Infinity, 0, 0] }, { frame: identity }, { type: "revolute" }, { type: "revoluteSpherical", point2: [0, 0, 0] }])
    await assert.rejects(createDirectLink(source, { ...good, ...bad }), JSON.stringify(bad));

// ArchiveOut and ArchiveIn: a restored joint goes on with the same bits.
for (const { input, rows } of cases) {
    const link = await make(input, rows[0], false), restored = await createDirectLink(source, good);
    step(link, rows[3]);
    restored.restore(link.checkpoint());
    assert.deepEqual(restored.checkpoint(), link.checkpoint());
    for (const row of rows.slice(4)) assert.deepEqual(step(restored, row), step(link, row));
}

// ChLinkDistance() against the compiled class: no link of an archive until it has bodies and a length.
const rod = await blankDistanceArchive(source);
assert.deepEqual([rod.tag, rod.time, ...[rod.disabled, rod.valid, rod.broken].map(Number), ...rod.local.flat(), rod.length,
    Number(rod.mode !== "rod")], blank);
assert.equal(rod.name, "");
await assert.rejects(writeDistanceArchive(source, rod));
assert.equal(typeof await writeDistanceArchive(source, { ...rod, bodyIds: [1, 2], length: 1 }), "string");

// The memory of an instance after a full run and the largest archive that it reads, refused.
const { instantiate } = WebAssembly;
let raw;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    raw = instance.exports;
    return instance;
};
const measured = await make(cases[1].input, cases[1].rows[0], false);
WebAssembly.instantiate = instantiate;
for (const row of cases[1].rows) step(measured, row);
assert.throws(() => measured.restore(new Uint8Array(4096)));
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link direct: ${cases.length} cases, worst ${worst.toExponential(2)}, memory ${(memory / 2 ** 20).toFixed(1)} MiB`);
