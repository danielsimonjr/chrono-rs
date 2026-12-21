// Reuse one Wasm instance across each changing ChSystemNSC descriptor sequence.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAdmmSequence } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("solver-remap.csv", import.meta.url), "utf8");
const cases = csv.trim().split("\n");
const masks = [0, 1, 3, 3, 2, 3, 1, 0, 2, 3, 0];
assert.equal(cases.length, masks.length * 2);
const sequence = await createAdmmSequence(source);
for (const mode of [0, 1]) {
    sequence.reset();
    for (const [tick, mask] of masks.entries()) {
        const words = cases[mode * masks.length + tick].split(",").map(Number);
        let cursor = 0;
        const take = n => words.slice(cursor, cursor += n);
        const [solver, step, detected, n, m, mu, rhoBilaterals, maxIterations] = take(8);
        assert.deepEqual([solver, step, detected, n], [mode, tick, mask, 12]);
        const inverse = take(n), free = take(n);
        const bilateral = [], contacts = [], rows = [];
        let active = 0;
        for (let i = 0; i < m; ++i) {
            const [key, bias, compliance] = take(3);
            const values = take(n);
            if (i < 3) {
                bilateral.push(key);
            } else {
                const id = Math.floor(key / 10), axis = i % 3;
                assert.ok(id === 1 || id === 2);
                assert.equal(key % 10, axis);
                if (!axis) contacts.push({ id, basis: [] });
                const point = contacts.at(-1);
                assert.equal(point.id, id);
                const offset = 6 * (id - 1);
                point.basis.push(values.slice(offset, offset + 3));
                active |= 1 << (id - 1);
            }
            rows.push({ jacobian: values.map((value, j) => [j, value]), bias, compliance,
                unilateral: i >= 3 && i % 3 === 0 });
        }
        assert.equal(active, mask);
        assert.deepEqual(bilateral, [100, 101, 102]);
        const keys = { bilateral, contacts };
        const settings = { friction: contacts.map(() => mu), precondition: true, rhoBilaterals, maxIterations,
            primalTolerance: 0, dualTolerance: 0, acceleration: mode ? "nesterov" : "basic" };
        const before = structuredClone([rows, keys, settings]);
        const out = await sequence.solveContacts(inverse, free, rows, keys, settings);
        assert.deepEqual([rows, keys, settings], before);
        assert.equal(out.iterations, 6);
        assert.equal(out.converged, false);
        const expected = take(m + 2 + n + m);
        const actual = [...out.seed, out.primal, out.dual, ...out.velocity, ...out.lambda];
        assert.equal(actual.length, expected.length);
        actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-11,
            `mode ${mode}, tick ${tick}, field ${i}: ${x} vs ${expected[i]}`));
        assert.equal(cursor, words.length);
        // Output buffers are copies. Mutations must not corrupt the next warm start.
        out.velocity.fill(NaN);
        out.lambda.fill(Infinity);
    }
}

sequence.reset();
const axis = [[1,0,0], [0,1,0], [0,0,1]];
const point = { id: 4, basis: axis };
const rows = [0,1,2].map(i => ({ jacobian: [[i,1]], unilateral: i === 0 }));
const blocks = [[1,0,0,0,1,0,0,0,1]];
const free = [-1, .2, -.3];
const options = { friction: [.5], maxIterations: 1, stepAdjustment: { policy: "balanced-unscaled" } };
const solve = (contacts, config = options) =>
    sequence.solveBlocks(blocks, free, rows, { contacts }, config);
const first = await solve([point]);
assert.deepEqual([...first.seed], [0, 0, 0]);
for (const bad of [
    { ...point, id: -1 }, { ...point, id: 2 ** 32 }, { ...point, id: .5 },
    { id: 4, basis: [axis[0], axis[0], axis[2]] },
    { id: 4, basis: [axis[0], axis[1], [0,0,.5]] },
]) {
    await assert.rejects(solve([bad]), RangeError);
}
await assert.rejects(solve([]), RangeError);
await assert.rejects(solve([point], { ...options, warmVelocity: [0,0,0] }), RangeError);
await assert.rejects(solve([point], { ...options, rho: -1 }), RangeError);
await assert.rejects(sequence.solveContacts([1], [0], [], {}), RangeError);
await assert.rejects(sequence.solveContacts([1,1,1], free, [...rows, ...rows], { contacts: [point, point] },
    { friction: [.5, .5] }), RangeError);
const rotated = { id: 4, basis: [[0,1,0], [-1,0,0], [0,0,1]] };
const moved = [ { jacobian: [[1,1]], unilateral: true }, { jacobian: [[0,-1]] }, { jacobian: [[2,1]] } ];
const pending = sequence.solveContacts([1,1,1], free, moved, { contacts: [rotated] }, options);
assert.throws(() => sequence.reset(), RangeError);
await assert.rejects(solve([point]), RangeError);
const second = await pending;
assert.deepEqual([...second.seed], [first.lambda[1], -first.lambda[0], first.lambda[2]]);
await sequence.solveContacts([1,1,1], free, [], {});
assert.deepEqual([...(await solve([point])).seed], [0,0,0]);

// The raw ABI leaves the last snapshot intact after a malformed capture.
const { exports: wasm } = await WebAssembly.instantiate(source);
function input(words) {
    const offset = wasm.input_buffer(8 * words.length);
    const view = new DataView(wasm.memory.buffer, offset, 8 * words.length);
    words.forEach((v, i) => view.setFloat64(8 * i, v, true));
}
input([8, 9, .125, 1, 2]);
assert.equal(wasm.admm_warm_capture(1, 2, 0), 1);
for (const bad of [[8, 8, .125, 1, 2], [8, 9, NaN, 1, 2], [8, 9, .125, 1]]) {
    input(bad);
    assert.equal(wasm.admm_warm_capture(1, 2, 0), -1);
}
input([9, 11, 8]);
assert.equal(wasm.admm_warm_prepare(1, 3, 0), 4);
assert.deepEqual([...new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 4)], [.125, 2, 0, 1]);
