// Independent ChFfrfBody evaluations from modal-ffrf.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFfrf } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("modal-ffrf.csv", import.meta.url), "utf8");
const [line, ...cases] = csv.trim().split("\n").map(line => line.split(",").map(Number));
const [n, count] = line, d = n + 6;
assert.deepEqual([n, count, cases.length], [24, 2, 5]);
let cursor = 2;
const read = k => line.slice(cursor, cursor += k);
const ref = {
    boundary: Array.from({ length: count }, () => read(3)),
    rotations: Array.from({ length: count }, () => read(4)),
    stiffness: read(n*n), damping: read(n*n), gamma: read(6*n), m0: read(d*d), c: read(3*n*d), h: read(9*n*n)
};
assert.equal(cursor, line.length);
const body = await createFfrf(module, ref);
ref.stiffness.fill(0); // the evaluator owns its snapshot
for (const row of cases) {
    const state = {
        rotation: row.slice(1, 5), gravity: row.slice(5, 8),
        q: row.slice(8, 8+n), speed: row.slice(8+n, 8+n+d)
    };
    const e = body.evaluate(state);
    let i = 8 + n + d;
    for (const group of [e.elasticRate, e.convective, e.localMass, e.mass, e.force,
                         e.constraint, e.constraintRate, e.jacobian]) {
        for (const x of group) {
            const y = row[i++];
            assert.ok(Math.abs(x - y) < 2e-9 * (1 + Math.abs(y)), `t=${row[0]} #${i}: ${x} vs ${y}`);
        }
    }
    assert.equal(i, row.length);
    assert.throws(() => body.evaluate({ ...state, rotation: [0,0,0,0] }));
    assert.throws(() => body.evaluate({ ...state, speed: [] }));
    state.q[3] = Math.PI;
    assert.throws(() => body.evaluate(state));
}
await assert.rejects(createFfrf(module, { ...ref, h: [] }));
await assert.rejects(createFfrf(module, { ...ref, rotations: [[1,0,0,0]] }));

// Reject malformed reductions at construction, while allowing the six
// shared rigid directions of the original reference inertia.
for (const j of [0, 3, 6, d - 1]) {
    const m0 = ref.m0.slice();
    m0[j*d+j] = 0;
    await assert.rejects(createFfrf(module, { ...ref, m0 }));
}
const dependent = ref.gamma.slice();
for (let i = 0; i < n; i++) dependent[6*i+1] = dependent[6*i];
for (const bad of [{ gamma: dependent }, { c: ref.c.slice(1) }, { rotations: [] },
    { damping: new Float64Array(n*n).fill(Infinity) }, { boundary: [[0,0,0],[0,0,NaN]] },
    { rotations: [[0,0,0,0],[1,0,0,0]] }]) {
    await assert.rejects(createFfrf(module, { ...ref, ...bad }));
}
const zero = { q: new Float64Array(n), speed: new Float64Array(d) };
const initial = body.evaluate(zero);
assert.throws(() => body.evaluate({ ...zero, speed: new Float64Array(d).fill(Number.MAX_VALUE) }));
assert.throws(() => body.evaluate({ ...zero, gravity: [NaN,0,0] }));
assert.deepEqual(body.evaluate(zero), initial);

const raw = (await WebAssembly.instantiate(module, {})).exports;
const constants = line.slice(2);
for (const length of [0, constants.length - 1, constants.length, constants.length + 1]) {
    const ptr = raw.mesh_values(length);
    const data = new Float64Array(raw.memory.buffer, ptr, length);
    data.set(constants.slice(0, length));
    assert.equal(raw.ffrf_validate(n, count, 6), Number(length === constants.length));
    assert.equal(raw.ffrf_validate(0xffffffff, count, 6), 0);
    assert.equal(raw.ffrf_validate(n, 0xffffffff, 6), 0);
    assert.equal(raw.ffrf_validate(n, count, 5), 0);
    assert.equal(raw.ffrf_evaluate(n, count, 6), 0);
}
