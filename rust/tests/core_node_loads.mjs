// Replays rust/tests/core-node-loads.csv (src/tests/rust/core-node-loads.sh, which documents its rows) through
// createNodeLoad: the load objects of ChLoadsNodeXYZ.h, with the ComputeForce of the derived classes in JavaScript.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNodeLoad } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("core-node-loads.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(rows.length, 72);
// The tolerances of core_node_loads.rs. Measured here: 5.3e-15 and 7.2e-6.
const CLOSED = 1e-14, DIFFERENCE = 2e-5;
const worst = { [CLOSED]: 0, [DIFFERENCE]: 0 };
const near = (what, own, reference, tolerance = CLOSED) => {
    assert.equal(own.length, reference.length, what);
    own.forEach((a, i) => {
        const error = Math.abs(a - reference[i]) / Math.max(1, Math.abs(reference[i]));
        assert.ok(error <= tolerance, `${what}: ${a} ${reference[i]}`);
        worst[tolerance] = Math.max(worst[tolerance], error);
    });
};
const types = ["constant", "ramp", "sine", "sineStep"];
const modulation = ([type, ...p]) => ({ type: types[type], values: type === 3 ? [p[0], p[2], p[1], p[3]] : p });
const law = (code, p) => [
    () => ({ type: "absolute", force: p.slice(0, 3), modulation: modulation(p.slice(3, 8)) }),
    () => ({ type: "spring", stiffness: p[0], damping: p[1], restLength: p[2] }),
    () => ({ type: "bushing", laws: [0, 5, 10].map(i => modulation(p.slice(i, i + 5))), damping: p.slice(15) }),
    () => (x, v) => x.map((xi, i) => -p[0] * xi - p[1] * x.reduce((s, y) => s + y * y, 0) * xi - p[2] * v[i]),
][code]();
const node = (d, position = d.slice(0, 3)) => ({ position, velocity: d.slice(3, 6), offset: d[9], fixed: d[10] === 0 });
const body = d => ({ position: d.slice(0, 3), rotation: d.slice(3, 7), velocity: d.slice(7, 10),
    angularVelocity: d.slice(10, 13), offset: d[19], fixed: d[20] === 0 });
async function build(d, compiledQuirks) {
    const options = { law: law(d[1], d.slice(13, 31)), stiff: d[2] === 1, compiledQuirks };
    if (d[0] === 2) {
        // The load is made with the node at its reference position, then the node moves.
        const at = d.slice(31, 42);
        const load = await createNodeLoad(module, { ...options, node: node(at, at.slice(6, 9)), body: body(d.slice(42)) });
        if (d[5] === 1) load.setApplicationFrameB({ position: d.slice(6, 9), rotation: d.slice(9, 13) });
        load.setNode(node(at));
        return load;
    }
    return createNodeLoad(module, { ...options, node: node(d.slice(31)), ...(d[0] === 1 ? { nodeB: node(d.slice(42)) } : {}) });
}
for (let id = 0; id < 24; id++) {
    const [record, update, state] = [0, 1, 2].map(i => {
        assert.deepEqual(rows[3 * id + i].slice(0, 2), [i, id]);
        return rows[3 * id + i].slice(2);
    });
    const onBody = record[0] === 2, n = [3, 6, 9][record[0]];
    for (const quirks of [true, false]) {
        const load = await build(record, quirks);
        load.update(record[4]);
        const reference = quirks ? update : state;
        near(`${id} Q`, load.q(), reference.slice(0, n));
        near(`${id} force`, quirks || !onBody ? load.force() : load.localForce(), reference.slice(n, n + 3));
        if (!quirks) near(`${id} world force`, load.force(), state.slice(0, 3));
        let at = n + 3;
        if (onBody) {
            const frame = load.applicationFrameB(), world = load.absoluteFrameB();
            near(`${id} application`, [...frame.position, ...frame.rotation], update.slice(at, at + 7));
            near(`${id} absolute`, [...world.position, ...world.rotation, ...world.velocity, ...world.angularVelocity],
                state.slice(n + 3, n + 16));
            at += 20;
        }
        assert.equal(load.isStiff(), record[2] === 1);
        assert.equal(load.supportsCheckpoint(), true);
        const j = load.jacobians(), krm = load.krm(0.9, -0.4, 1.3);
        if (load.isStiff()) {
            for (const [what, m] of [["K", j.k], ["R", j.r], ["KRM", krm]]) {
                near(`${id} ${what}`, m.flat(), update.slice(at, at + n * n), DIFFERENCE);
                at += n * n;
            }
            assert.ok(j.m.flat().every(v => v === 0));
        } else assert.deepEqual([j, krm], [null, null]);
        assert.equal(at, update.length);
        if (!quirks) near(`${id} residual`, load.residual(14, 0.7), state.slice(-14));
    }
}

// The example of the README.
{
    const load = await createNodeLoad(module, { node: { position: [0, 0, 2] }, body: { position: [0, 0, 0] },
        law: { type: "spring", stiffness: 100, restLength: 1 }, stiff: true });
    load.setApplicationFrameB({ position: [0, 0, 0], rotation: [1, 0, 0, 0] });
    near("example", load.force(), [0, 0, -100]);
    near("example", load.jacobians().k[2].slice(0, 3), [0, 0, 100], DIFFERENCE);
    load.setLaw((position, velocity) => position.map((x, i) => -100 * x - 2 * velocity[i]));
    near("example", load.force(), [0, 0, -200]);
}

// Getters, setters and copies.
const record = id => rows[3 * id].slice(2);
{
    const load = await build(record(7), false);
    const { stiffness, damping, restLength } = load.law();
    assert.deepEqual([stiffness, damping, restLength], [120, 5, 0.25]);
    assert.deepEqual([load.node().position, load.nodeB().position, load.body()], [[0.3, 0.7, -0.2], [-0.4, 0.1, 0.5], undefined]);
    const copy = load.clone(), force = load.force();
    load.setLaw({ type: "spring", stiffness: 60 });
    load.setStiff(false);
    near("spring", load.force(), [-42, -36, 42], CLOSED);
    assert.deepEqual([copy.force(), copy.isStiff(), load.isStiff(), copy.law().stiffness], [force, true, false, 120]);
    load.setNodeB({ position: [0.3, 0.7, 0.8] });
    near("moved", load.force(), [0, 0, 60], CLOSED);
    assert.deepEqual(copy.force(), force);
    assert.throws(() => load.applicationFrameB());
    assert.throws(() => load.setApplicationFrameB({ position: [0, 0, 0], rotation: [1, 0, 0, 0] }));
    assert.throws(() => load.setBody({ position: [0, 0, 0] }));
}
{
    const load = await build(record(18), false);
    const frame = load.applicationFrameB();
    load.setBody({ position: [0, 0, 0] });
    assert.deepEqual(load.body().position, [0, 0, 0]);
    near("frame", load.absoluteFrameB().position, frame.position);
    near("frame", load.applicationFrameB().rotation, frame.rotation);
    // Refused changes keep the load.
    const force = load.force();
    for (const bad of [() => load.setLaw({ type: "absolute", force: [1, 2, 3] }), () => load.setLaw({ type: "glue" }),
        () => load.setLaw({ type: "bushing", laws: [{ type: "constant", values: [NaN] }] }),
        () => load.setLaw({ type: "spring", stiffness: -1 }), () => load.setLaw(() => [1, 2]), () => load.setLaw(() => [1, NaN, 2]),
        () => load.setApplicationFrameB({ position: [0, 0, 0], rotation: [2, 0, 0, 0] }), () => load.update(NaN), () => load.setStiff(1),
        () => load.setNode({ position: [0, Infinity, 0] }), () => load.setNode({ position: [0, 0, 0], offset: 1.5 }),
        () => load.setBody({ position: [0, 0, 0], rotation: [0, 0, 0, 0] }), () => load.residual(2, 1), () => load.residual(0, 1), () => load.residual(24577, 1)]) {
        assert.throws(bad, undefined, String(bad));
        assert.deepEqual(load.force(), force);
    }
}
for (const bad of [{ node: { position: [0, 0, 0] }, law: { type: "spring", stiffness: 1 } }, { law: { type: "spring", stiffness: 1 } },
    { node: { position: [0, 0, 0] }, nodeB: { position: [1, 0, 0] }, body: { position: [0, 0, 0] }, law: { type: "spring", stiffness: 1 } }])
    await assert.rejects(createNodeLoad(module, bad));

// The raw export: another kind, a cut record and a wrong number of answers are refused; the largest residual fits.
{
    const { exports: wasm } = await WebAssembly.instantiate(module, {});
    const call = (op, values) => {
        const at = wasm.mesh_values(values.length) >>> 0;
        new Float64Array(wasm.memory.buffer, at, values.length).set(values);
        return wasm.node_load_object(op);
    };
    const probe = record(5);
    assert.equal(call(0, probe), 6 * 8);
    assert.equal(call(1, [...probe, ...Array(24).fill(1)]), 33 + 14 + 4 * 9);
    for (const forces of [21, 23, 27]) assert.equal(call(1, [...probe, ...Array(forces).fill(1)]), -1);
    assert.equal(call(2, probe), -1);
    assert.equal(call(1, [3, ...probe.slice(1)]), -1);
    assert.equal(call(1, probe.slice(0, 40)), -1);
    assert.equal(call(1, []), -1);
    const large = record(4);
    large[42] = 6 * 4096;
    assert.equal(call(1, [...large, 1, 1, 1]), 33 + 6 * 4096);
    large[42]++;
    assert.equal(call(1, [...large, 1, 1, 1]), -1);
    assert.ok(wasm.memory.buffer.byteLength < 96 << 20);
    console.log(`node load objects: largest errors ${worst[CLOSED]} and ${worst[DIFFERENCE]}, Wasm memory ${wasm.memory.buffer.byteLength} bytes`);
}
