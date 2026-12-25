// Replay ChExtruderBeamEuler and ChExtruderBeamIGA against src/tests/rust/fea-extruder.sh through WebAssembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBeamExtruder } from "../web/chrono.mjs";

const wasm = await readFile(process.argv[2]);
const rows = (await readFile(new URL("fea-extruder.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
const POSITION = 1e-16;
let worst = 0, added = 0, knots = 0;
const near = (got, want) => {
    assert.equal(got.length, want.length);
    got.forEach((x, i) => { worst = Math.max(worst, Math.abs(x - want[i])); });
};
// Signed zeros are equal.
const equal = (a, b) => assert.deepEqual(a.map(x => x + 0), b.map(x => x + 0));

for (const s of rows.filter(r => r[0] === 0)) {
    const order = s[2];
    const options = { order, length: s[3], speed: s[4], outlet: { position: s.slice(5, 8), rotation: s.slice(8, 12) } };
    const ex = await createBeamExtruder(wasm, { ...options, compiledQuirks: true });
    const documented = await createBeamExtruder(wasm, options);
    for (const r of rows.filter(r => r[0] === 1 && r[1] === s[1])) {
        if (r[2] === s[13]) ex.setContact(s[12]);
        const had = ex.elementCount();
        const step = ex.update(r.slice(3, 6));
        assert.deepEqual(documented.update(r.slice(3, 6)), step);
        assert.deepEqual([step === null ? 0 : 1, ex.nodeCount(), ex.elementCount()], r.slice(6, 9));
        const m = ex.motor(), contact = ex.contact();
        assert.deepEqual([m.node + 1, m.speed], [r[7], s[4]]);
        near([m.offset, ...m.position], r.slice(9, 13));
        equal(m.rotation, r.slice(13, 17));
        assert.deepEqual(contact ? [contact.nodes.length, contact.nodes.at(-1)] : [0, -1], r.slice(17));
        if (contact) assert.equal(contact.radius, s[12]);
        if (!step) continue;
        added++;
        const of = kind => rows.filter(o => o[0] === kind && o[1] === r[1] && o[2] === r[2]);
        const [n] = of(2), node = ex.node(step.node);
        assert.equal(step.node, n[3]);
        near([...node.position, ...node.velocity, ...node.reference], [...n.slice(4, 7), ...n.slice(11, 17)]);
        equal(node.rotation, n.slice(7, 11));
        near(documented.node(step.node).position.map((x, i) => x + s[5 + i]), n.slice(4, 7));
        assert.deepEqual(step.moved, of(3).map(o => o[3]));
        for (const o of of(3)) near(ex.node(o[3]).position, o.slice(4));
        assert.equal(step.element, ex.elementCount() > had ? had : null);
        if (order > 0 && step.element !== null)
            assert.deepEqual(step.changed, Array.from({ length: Math.min(had, order + 1) }, (_, i) => had - 1 - i));
        for (const o of of(4)) {
            const e = ex.element(o[3]);
            assert.deepEqual([...e.nodes, ...e.knots], o.slice(4));
            knots += e.knots.length;
        }
    }
}
assert.deepEqual([added, knots], [49, 452]);
console.log(`${added} nodes, ${knots} equal knots, largest error ${worst} m`);
assert(worst <= POSITION);

const good = { order: 10, length: 0.1, speed: 1 };
for (const bad of [{ order: 11 }, { order: -1 }, { order: 0.5 }, { length: 0 }, { length: NaN }, { speed: Infinity },
    { speed: undefined }, { outlet: { position: [0, 0] } }, { outlet: { rotation: [2, 0, 0, 0] } }, { compiledQuirks: 1 }])
    await assert.rejects(createBeamExtruder(wasm, { ...good, ...bad }), undefined, JSON.stringify(bad));
// The most nodes stay below 96 MiB of memory.
const { instantiate } = WebAssembly;
let instance;
WebAssembly.instantiate = async (...a) => {
    const result = await instantiate.apply(WebAssembly, a);
    instance = result.instance ?? result;
    return result;
};
const ex = await createBeamExtruder(wasm, good);
WebAssembly.instantiate = instantiate;
assert.equal(ex.contact(), null);
assert.throws(() => ex.setContact(0));
assert.throws(() => ex.element(0));
assert.equal(ex.update([0, 0, -1]), null);
ex.setContact(0.02);
while (ex.nodeCount() < 65536) ex.update([0, 0, 0]);
const before = [ex.motor(), ex.elementCount(), ex.contact().nodes.length];
for (const p of [[0, 0, 0], [0, NaN, 0], [0, 0]]) assert.throws(() => ex.update(p));
assert.throws(() => ex.setContact(-1));
assert.throws(() => ex.node(65536));
assert.deepEqual([ex.motor(), ex.elementCount(), ex.contact().nodes.length], before);
assert.deepEqual(before.slice(1), [65526, 65536]);
const memory = instance.exports.memory.buffer.byteLength / 2 ** 20;
console.log(`memory ${memory} MiB`);
assert(memory < 96);
