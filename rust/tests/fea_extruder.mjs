// Replay ChExtruderBeamEuler and ChExtruderBeamIGA against src/tests/rust/fea-extruder.sh through WebAssembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBeamExtruder, createMixedMesh } from "../web/chrono.mjs";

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

// The steps between the Updates against the compiled system, with the bounds of fea_extruder.rs.
const motion = (await readFile(new URL("fea-extruder-motion.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
const MOTION = [[4e-11, 6e-10, 4e-9, 2e-7], [8e-10, 9e-10, 1.3e-7, 3e-7], [1.5e-8, 9e-8, 1.1e-6, 2.4e-5], [8e-7, 4e-5, 8e-5, 1e-2]];
const round = { diameter: 0.01, density: 2700, young: 5e8, shear: 3.5e8 };
let steps = 0;
for (const s of rows.filter(r => r[0] === 0)) {
    const order = s[2], mesh = await createMixedMesh(wasm, { gravity: [0, -2, 0.5] });
    mesh.setCompiledQuirks(true);
    const ex = mesh.addBeamExtruder({ order, length: s[3], speed: s[4], outlet: { position: s.slice(5, 8), rotation: s.slice(8, 12) },
        ...round, damping: order === 0 ? 1e-3 : 0, compiledQuirks: true });
    const errors = [0, 0, 0, 0], restart = order === 0 || order === 3;
    for (const r of motion.filter(r => r[0] === s[1])) {
        ex.update();
        mesh.step(0.01);
        steps++;
        const nodes = ex.nodes(), n = nodes.length;
        assert.equal(n, r[3]);
        nodes.filter((_, i) => restart || i === 0 || i + 3 >= n).forEach((node, k) => {
            const want = r.slice(4 + 13 * k, 17 + 13 * k), { time, x, v } = mesh.node(node, "xyzrot");
            assert(Math.abs(time - r[2]) < 1e-12);
            [...x, ...v].forEach((g, j) => {
                const part = [0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3][j];
                errors[part] = Math.max(errors[part], Math.abs(g - want[j]));
            });
            if (restart) mesh.setNodeState(node, { x: want.slice(0, 7), v: want.slice(7), a: Array.from(mesh.nodeAcceleration(node)) });
        });
    }
    console.log(`scene ${s[1]} order ${order}: ${errors.map(e => e.toExponential(1)).join(" ")}`);
    errors.forEach((e, k) => assert(e <= MOTION[order][k], `scene ${s[1]}: ${e}`));
}
assert.equal(steps, motion.length);

// By default the beam leaves the outlet straight at the speed of the motor.
{
    const mesh = await createMixedMesh(wasm), beam = { length: 0.02, speed: 0.15, ...round, damping: 1e-3 };
    const ex = mesh.addBeamExtruder({ ...beam, outlet: { position: [1, 2, 3] } });
    assert.deepEqual([ex.ground, ex.motor, ex.nodes(), ex.elements()], [0, 0, [1], []]);
    let first = null;
    for (let i = 0; i < 100; i++) {
        const step = ex.update();
        first ??= step;
        mesh.step(0.01);
    }
    assert.deepEqual(first, { node: 1, element: 0, moved: [], changed: [] });
    assert.equal(ex.elements().length, 8);
    ex.nodes().forEach((node, i) => {
        const { x, v } = mesh.node(node, "xyzrot");
        const want = [1, 2, 3.15 - 0.02 * i, 1, 0, 0, 0, 0, 0, 0.15, 0, 0, 0];
        [...x, ...v].forEach((g, j) => assert(Math.abs(g - want[j]) < 1e-10, `node ${i}: ${g} for ${want[j]}`));
    });
    const count = mesh.counts().nodes;
    for (const bad of [{ order: 11 }, { length: 0 }, { diameter: -1 }, { young: NaN }, { shear: undefined }, { outlet: { rotation: [2, 0, 0, 0] } },
        { compiledQuirks: 1 }, { density: 0, order: 2 }])
        assert.throws(() => mesh.addBeamExtruder({ ...beam, ...bad }), undefined, JSON.stringify(bad));
    assert.equal(mesh.counts().nodes, count);
    for (let i = 1; i < 64; i++) mesh.addBeamExtruder(beam);
    assert.throws(() => mesh.addBeamExtruder(beam));
}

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
