// The contact managers of tracked vehicles replayed through Wasm from the real Chrono classes. The CSV is the file
// that the native test reads. Tolerance: 1e-12 relative to max(1, |value|): Chrono turns points and directions with
// the rotation matrix of a frame, the port with its quaternion. Counts, flags and booleans must be equal.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// Keep the instance, to call the raw exports and read the memory size.
let instance;
const instantiate = WebAssembly.instantiate.bind(WebAssembly);
WebAssembly.instantiate = async (...a) => {
    const r = await instantiate(...a);
    instance = r instanceof WebAssembly.Instance ? r : r.instance;
    return r;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-contact.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const corrected = (await readFile(new URL("track-contact-corrected.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(corrected.length, 42);
const TOLERANCE = 1e-12;
let worst = 0;
const close = (a, b, what) => {
    const error = Math.abs(a - b) / Math.max(1, Math.abs(b));
    worst = Math.max(worst, error);
    assert.ok(error <= TOLERANCE, `${what}: ${a} vs ${b}`);
};

// ChTrackContactManager: one call per case.
const frames = rows.filter(r => r[0] === 0).map(r => ({ position: r.slice(2, 5), rotation: r.slice(5, 9) }));
const [, nl, nr] = rows.find(r => r[0] === 1);
const range = (a, n) => Array.from({ length: n }, (_, i) => a + i);
const parts = { chassis: 0, sprocket: [1, 2], idler: [3, 4], shoes: [range(5, nl), range(5 + nl, nr)] };
let steps = 0, written = 0, drawn = 0;
for (const c of rows.filter(r => r[0] === 2)) {
    const k = c[1];
    const script = rows.filter(r => r[0] === 3 && r[1] === k).map(r => ({
        add: r[3], time: 0.01 * r[2] + 0.1 * k,
        contacts: rows.filter(q => q[0] === 4 && q[1] === k && q[2] === r[2]).map(q => ({
            a: q[4], b: q[5], pointA: q.slice(6, 9), pointB: q.slice(9, 12),
            plane: [q.slice(12, 15), q.slice(15, 18), q.slice(18, 21)], distance: q[21],
            force: q.slice(22, 25), torque: q.slice(25, 28) })) }));
    const expected = rows.filter(r => r[0] === 5 && r[1] === k);
    const setup = { compiledQuirks: true, shoeIndex: [c[2], c[3]], collect: c[4] === 1, frames, parts,
        renderNormals: k !== 3, renderForces: k === 2 ? null : k === 3 ? 1e-3 : 2e-3 };
    const result = world.trackContactManager(setup, script);
    // Default mode (compiledQuirks off) matches corrected C++ GetSprocketResistiveTorque (#945).
    const correctedResult = world.trackContactManager({ ...setup, compiledQuirks: false }, script);
    const correctedExpected = corrected.filter(r => r[0] === 5 && r[1] === k);
    assert.equal(correctedResult.length, correctedExpected.length);
    correctedResult.forEach((got, i) => {
        const e = expected[i], ce = correctedExpected[i], what = `corrected case ${k} step ${i}`;
        assert.equal(got.flags, e[3], what);
        assert.deepEqual(got.inContact, e.slice(4, 17).map(v => v === 1), what);
        assert.deepEqual(got.counts, e.slice(23, 30), what);
        got.sprocketTorque.flat().forEach((v, n) => close(v, ce[3 + n], what));
    });
    // WriteContacts: the numbers of the compiled file, in the same six digits.
    const text = world.trackContactsText(setup, script), lines = rows.filter(r => r[0] === 16 && r[1] === k);
    assert.equal(text === null, k === 2);
    assert.deepEqual((text ?? "").split("\n").slice(0, -1).map(l => l.slice(0, -1).split(",").map(Number)),
        lines.map(r => r.slice(3)));
    assert.equal(result.length, expected.length);
    result.forEach((got, i) => {
        const e = expected[i], what = `case ${k} step ${i}`;
        assert.equal(got.flags, e[3], what);
        assert.deepEqual(got.inContact, e.slice(4, 17).map(v => v === 1), what);
        got.sprocketTorque.flat().forEach((v, n) => close(v, e[17 + n], what));
        assert.deepEqual(got.counts, e.slice(23, 30), what);
        assert.equal(got.row !== null, e[30] === 1, what);
        if (got.row) {
            assert.equal(got.row.length, e.length - 31, what);
            got.row.forEach((v, n) => close(v, e[31 + n], what));
            written++;
        }
        const segments = rows.filter(r => r[0] === 15 && r[1] === k && r[2] === i);
        assert.equal(got.segments.length, segments.length, what);
        got.segments.forEach((s, n) => {
            s.ends.flat().forEach((v, m) => close(v, segments[n][4 + m], what));
            assert.deepEqual(s.color, segments[n].slice(10), what);
            drawn++;
        });
        steps++;
    });
}
assert.equal(steps, 24);
assert.equal(drawn, 131);
console.log(`track contact manager: ${steps} steps, ${written} rows, largest relative error ${worst.toExponential(3)}`);

// Process(ChTrackTestRig*) on real rigs. Chrono builds every assembly of a JSON file on the left side.
steps = 0;
for (const h of rows.filter(r => r[0] === 11)) {
    const k = h[1], side = h[2], shoes = h[4];
    const frames = rows.filter(r => r[0] === 10 && r[1] === k).map(r => ({ position: r.slice(3, 6), rotation: r.slice(6, 10) }));
    const pair = v => (side === 0 ? [v, null] : [null, v]);
    const parts = { chassis: 0, sprocket: pair(1), idler: pair(2),
        shoes: side === 0 ? [range(3, shoes), []] : [[], range(3, shoes)] };
    const script = rows.filter(r => r[0] === 12 && r[1] === k).map(r => ({
        add: r[3], time: 0.01 * r[2] + 0.1 * k,
        contacts: rows.filter(q => q[0] === 13 && q[1] === k && q[2] === r[2]).map(q => ({
            a: q[4], b: q[5], pointA: q.slice(6, 9), pointB: q.slice(9, 12),
            plane: [q.slice(12, 15), q.slice(15, 18), q.slice(18, 21)], distance: q[21],
            force: q.slice(22, 25), torque: q.slice(25, 28) })) }));
    const shoeIndex = side === 0 ? [h[5], 0] : [0, h[5]];
    const expected = rows.filter(r => r[0] === 14 && r[1] === k);
    const result = world.trackContactManager({ mode: side === 0 ? "rigLeft" : "rigRight", compiledQuirks: true,
        shoeIndex, collect: h[6] === 1, frames, parts }, script);
    const correctedRig = world.trackContactManager({ mode: side === 0 ? "rigLeft" : "rigRight",
        shoeIndex, collect: h[6] === 1, frames, parts }, script);
    const correctedRigExpected = corrected.filter(r => r[0] === 14 && r[1] === k);
    assert.equal(correctedRig.length, correctedRigExpected.length);
    correctedRig.forEach((got, i) => {
        const e = expected[i], ce = correctedRigExpected[i], what = `corrected rig ${k} step ${i}`;
        assert.equal(got.flags, e[3], what);
        assert.equal(got.sprocketTorque[1 - side], null, what);
        got.sprocketTorque[side].forEach((v, n) => close(v, ce[3 + n], what));
    });
    assert.equal(result.length, expected.length);
    result.forEach((got, i) => {
        const e = expected[i], what = `rig ${k} step ${i}`;
        assert.equal(got.flags, e[3], what);
        assert.deepEqual(got.inContact, e.slice(4, 17).map(v => v === 1), what);
        assert.equal(got.sprocketTorque[1 - side], null, what);
        got.sprocketTorque[side].forEach((v, n) => close(v, e[17 + n], what));
        assert.deepEqual(got.counts, e.slice(20, 27), what);
        assert.equal(got.row !== null, e[27] === 1, what);
        if (got.row) got.row.forEach((v, n) => close(v, e[28 + n], what));
        steps++;
    });
}
assert.equal(steps, 18);
console.log(`track rig contact manager: ${steps} steps, largest relative error ${worst.toExponential(3)}`);

// ChTrackCollisionManager and the loads of ChTrackCustomContact.
const bodies = rows.filter(r => r[0] === 9).map(r => ({ tag: r[2], fixed: r[3] === 1, rotation: r.slice(7, 11) }));
const force = (kind, c) => {
    const k = { idler: 1e5, wheel: 2e5, ground: 3e5 }[kind];
    return [0, 1, 2].map(i => c.normal[i] * (-c.distance * k) + (c.pointB[i] - c.pointA[i]) * 37 + (i === 1 ? 0.5 * k : 0));
};
let collisions = 0, loads = 0;
worst = 0;
for (const m of rows.filter(r => r[0] === 6)) {
    const k = m[1];
    const list = rows.filter(r => r[0] === 7 && r[1] === k);
    const rounds = [0, 1].map(round => list.filter(r => Math.floor(r[2] / 40) === round).map(r => ({
        a: r[3], b: r[4], pointA: r.slice(5, 8), pointB: r.slice(8, 11), normal: r.slice(11, 14), distance: r[14] })));
    const result = world.trackCollisionManager({ idler: m[2] === 1, wheel: m[3] === 1, ground: m[4] === 1 },
        bodies, rounds, force);
    result.forEach((round, n) => {
        const keep = list.filter(r => Math.floor(r[2] / 40) === n).map(r => r[15] === 1);
        assert.deepEqual(round.keep, keep, `manager ${k} round ${n}`);
        assert.equal(round.supportsCheckpoint, false);
        collisions += keep.length;
        const expected = rows.filter(r => r[0] === 8 && r[1] === k && Math.floor(r[2] / 1000) === n);
        assert.equal(round.loads.length, expected.length, `manager ${k} round ${n}`);
        round.loads.forEach((l, i) => {
            assert.equal(l.body, expected[i][3]);
            [...l.force, ...l.point].forEach((v, j) => close(v, expected[i][4 + j], "load"));
            loads++;
        });
    });
}
assert.equal(collisions, 320);
console.log(`track collision manager: ${collisions} collisions, ${loads} loads, largest relative error ${worst.toExponential(3)}`);

// Rejections: no replaced kind, a body index out of range, a missing force.
assert.throws(() => world.trackCollisionManager({}, bodies, [[]], force));
assert.throws(() => world.trackCollisionManager({ idler: true }, bodies,
    [[{ a: 0, b: 99, pointA: [0, 0, 0], pointB: [0, 0, 0], normal: [0, 0, 1], distance: -1e-3 }]], force));
assert.throws(() => world.trackCollisionManager({ idler: true }, bodies,
    [[{ a: 2, b: 0, pointA: [0, 0, 0], pointB: [0, 0, 0], normal: [0, 0, 1], distance: -1e-3 }]], () => []));
assert.throws(() => world.trackContactManager({ frames, parts }, [{ time: NaN, contacts: [] }]));
for (const bad of [{ renderForces: NaN }, { renderForces: Infinity }, { renderNormals: 1 }])
    assert.throws(() => world.trackContactManager({ frames, parts, ...bad }, [{ time: 0, contacts: [] }]));
assert.throws(() => world.trackContactManager({ frames: frames.slice(0, 3), parts }, [{ time: 0, contacts: [] }]));
console.log("track contact rejections: ok");

// By default the sprocket torque is the torque on the sprocket: one contact reported with the sprocket as body B,
// and again as body A with the force on body B reversed, gives the same torque.
{
    const plane = [[0, 0, 1], [1, 0, 0], [0, 1, 0]];
    const onB = { a: 5, b: 1, pointA: [1, 2, 3], pointB: [1, 2, 3.001], plane, distance: -1e-3, force: [100, 5, 0],
        torque: [1, -2, 3] };
    const onA = { ...onB, a: 1, b: 5, pointA: onB.pointB, pointB: onB.pointA, force: [-100, -5, 0],
        torque: [-1, 2, -3] };
    const setup = quirks => ({ compiledQuirks: quirks, frames: Array.from({ length: 10 }, () => ({
        position: [0, 0, 0], rotation: [1, 0, 0, 0] })), parts: { chassis: 0, sprocket: [1, 2], idler: [3, 4],
        shoes: [[5, 6], [7, 8]] } });
    const torque = (c, quirks) => world.trackContactManager(setup(quirks),
        [{ add: 2, time: 0, contacts: [c] }])[0].sprocketTorque[0];
    const [b, a, quirk] = [torque(onB, false), torque(onA, false), torque(onA, true)];
    b.forEach((v, i) => {
        assert.ok(Math.abs(a[i] - v) < 1e-12, `${a} vs ${b}`);
        assert.ok(Math.abs(quirk[i] + v) < 1e-12, `${quirk} vs ${b}`);
    });
}

// Hostile sizes through the raw exports: a count that the input cannot hold must not reserve memory, and parts must
// name distinct bodies, so that one contact is stored at most twice.
{
    const ex = instance.exports;
    const raw = (name, numbers) => {
        const offset = ex.mesh_values(numbers.length) >>> 0;
        new Float64Array(ex.memory.buffer, offset, numbers.length).set(numbers);
        const before = ex.memory.buffer.byteLength;
        const n = ex[name]();
        return { n, grown: ex.memory.buffer.byteLength - before };
    };
    const MiB = 2 ** 20;
    const frame = [0, 0, 0, 1, 0, 0, 0];
    let r = raw("track_contact_manager", [0, 0, 0, 0, 0, 0, 0, 1, 1, ...frame, 0, -1, -1, -1, -1, 0, 0, 0, 0, 2 ** 20]);
    assert.ok(r.n === 0 && r.grown < 8 * MiB, `contact count: ${r.n} numbers, ${r.grown / MiB} MiB`);
    r = raw("track_collision_manager", [1, 0, 0, 2 ** 20]);
    assert.ok(r.n === 0 && r.grown < 8 * MiB, `body count: ${r.n} numbers, ${r.grown / MiB} MiB`);
    r = raw("track_collision_manager", [1, 0, 0, 1, 0xFF03, 1, 0, 0, 0, 2 ** 20]);
    assert.ok(r.n === 0 && r.grown < 8 * MiB, `collision count: ${r.n} numbers, ${r.grown / MiB} MiB`);
    r = raw("track_custom_contact_forces", [1, 0, 0, 1, 0, 2 ** 20, 0, 0]);
    assert.ok(r.n === 0 && r.grown < 8 * MiB, `kept count: ${r.n} numbers, ${r.grown / MiB} MiB`);
    // One body for every part.
    const contact = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1, 0, -1e-3, 1, 0, 0, 0, 0, 0];
    r = raw("track_contact_manager", [0, 0, 0, 0, 1, 0, 0, 1, 1, ...frame, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0xFFFF, 0, 1, ...contact]);
    assert.equal(r.n, 0, "parts that share a body");
    // One call writes at most 2^20 numbers. A contact manager step of three numbers writes 29, with one
    // number at the end, and a collision round of
    // one number writes three: the largest scripts are run, one step or round more is refused and leaves the input.
    const header = [0, 0, 0, 0, 0, 0, 0, 1, 1, ...frame, 0, -1, -1, -1, -1, 0, 0];
    const steps = n => [...header, ...Array.from({ length: n }, (_, i) => [0, 1e-3 * i, 0]).flat()];
    const most = Math.floor((2 ** 20 - 1) / 29);
    assert.equal(raw("track_contact_manager", steps(most)).n, 29 * most + 1);
    const refused = steps(most + 1);
    assert.equal(raw("track_contact_manager", refused).n, 0);
    assert.deepEqual(Array.from(new Float64Array(ex.memory.buffer, ex.output_buffer() >>> 0, refused.length)), refused);
    const rounds = n => [1, 0, 0, 0, ...Array(n).fill(0)];
    const third = Math.floor(2 ** 20 / 3);
    assert.equal(raw("track_collision_manager", rounds(third)).n, 3 * third);
    assert.equal(raw("track_collision_manager", rounds(third + 1)).n, 0);
    assert.ok(ex.memory.buffer.byteLength < 96 * MiB, `${ex.memory.buffer.byteLength / MiB} MiB`);
    console.log("track contact hostile sizes: ok");
}
