// Replay core-mass-properties.csv through Wasm. Tolerance 1e-12 relative to
// the largest entry of each row with a floor of 1e-15, as in the native
// replay: the matrix products sum in another order than Eigen.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { compositeInertia, defaultMassProperties, inertiaFromCluster, inertiaShiftMatrix, rotateInertia, translateInertia } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-mass-properties.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const RELATIVE = 1e-12;
const rowsOf = v => [0, 3, 6].map(i => v.slice(i, i + 3));
let worst = 0;
const close = (label, actual, expected) => {
    assert.equal(actual.length, expected.length, label);
    const scale = expected.reduce((m, x) => Math.max(m, Math.abs(x)), 0);
    const tolerance = Math.max(RELATIVE * scale, 1e-15);
    actual.forEach((v, k) => {
        worst = Math.max(worst, Math.abs(v - expected[k]) / Math.max(scale, 1e-300));
        assert.ok(Math.abs(v - expected[k]) <= tolerance, `${label} field ${k}: ${v} vs ${expected[k]}`);
    });
};

assert.equal(rows.length, 80);
for (const [n, row] of rows.entries()) {
    const label = `row ${n}`;
    if (row[0] === 0) {
        close(label, (await rotateInertia(module, rowsOf(row.slice(1, 10)), rowsOf(row.slice(10, 19)))).flat(), row.slice(19));
    } else if (row[0] === 1) {
        close(label, (await translateInertia(module, rowsOf(row.slice(1, 10)), row.slice(10, 13), row[13])).flat(),
            row.slice(14));
    } else if (row[0] === 2) {
        close(label, (await inertiaShiftMatrix(module, row.slice(1, 4))).flat(), row.slice(4));
    } else if (row[0] === 3) {
        const count = row[1];
        const bodies = Array.from({ length: count }, (_, i) => {
            const b = row.slice(2 + 22 * i, 2 + 22 * (i + 1));
            return { position: b.slice(0, 3), rotation: rowsOf(b.slice(3, 12)), inertia: rowsOf(b.slice(12, 21)), mass: b[21] };
        });
        const out = await inertiaFromCluster(module, bodies);
        const at = 2 + 22 * count;
        close(label, [out.mass], [row[at]]);
        close(label, out.center, row.slice(at + 1, at + 4));
        close(label, out.inertia.flat(), row.slice(at + 4));
    } else if (row[0] === 6) {
        const empty = await defaultMassProperties(module);
        assert.deepEqual([empty.mass, ...empty.center], row.slice(1));
        assert.deepEqual(empty.inertia, rowsOf(Array(9).fill(0)));
    }
}

const unit = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
// Test individual entries since a norm scaled by the axial square can hide
// the entire transverse moment.
const x = 2 ** 27;
const half = unit.map(row => row.map(v => v / 2));
const translated = await translateInertia(module, half, [x, 1, 0], 1);
assert.deepEqual(translated[0], [1.5, -x, 0]);
assert.equal(translated[1][0], -x);
assert.ok(translated[0][0] * translated[1][1] > translated[0][1] * translated[1][0]);
const pair = await inertiaFromCluster(module, [[x, 1, 0], [-x, -1, 0]].map(position =>
    ({ position, rotation: unit, inertia: half, mass: 1 })));
assert.equal(pair.mass, 2);
assert.deepEqual(pair.center, [0, 0, 0]);
assert.deepEqual(pair.inertia[0], [3, -2 * x, 0]);

for (const [offset, moment] of [[0, 0.5], [x, 0.5], [6371000, 0.001]]) {
    const part = { position: [offset, 0, 0], mass: 1, inertia: [moment, moment, moment] };
    const one = await compositeInertia(module, [part]);
    assert.deepEqual(one.center, part.position);
    assert.deepEqual(one.inertia, unit.map(row => row.map(v => moment * v)));
    assert.equal(one.referenceInertia[1][1], moment + offset * offset);
    const two = await compositeInertia(module, [part, { ...part, position: [offset + 2, 0, 0] }]);
    assert.deepEqual(two.center, [offset + 1, 0, 0]);
    assert.equal(two.inertia[0][0], 2 * moment);
    assert.equal(two.inertia[1][1], 2 * (moment + 1));
}

for (const call of [
    () => rotateInertia(module, unit, [[1, 0], [0, 1]]),
    () => rotateInertia(module, unit, [[Infinity, 0, 0], [0, 1, 0], [0, 0, 1]]),
    () => translateInertia(module, unit, [1e308, 0, 0], 4),
    () => translateInertia(module, unit, [1, 0, 0], NaN),
    () => inertiaShiftMatrix(module, [1, 2]),
    () => inertiaFromCluster(module, []),
    () => inertiaFromCluster(module, [{ position: [0, 0, 0], rotation: unit, inertia: unit, mass: 0 }]),
    () => inertiaFromCluster(module, [{ position: [0, 0, 0], rotation: unit, inertia: unit, mass: 1, extra: 1 }]),
    () => inertiaFromCluster(module, new Array(100001).fill({ position: [0, 0, 0], rotation: unit, inertia: unit, mass: 1 })),
]) {
    await assert.rejects(call(), RangeError);
}

// The largest accepted cluster stays well below the memory budget, and one
// above it is refused by the raw export without replacing the input.
const { exports: wasm } = await WebAssembly.instantiate(module);
const body = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 2];
let offset = wasm.mesh_values(22 * 100000);
let view = new Float64Array(wasm.memory.buffer, offset, 22 * 100000);
for (let i = 0; i < 100000; i++) view.set(body, 22 * i);
assert.equal(wasm.inertia_from_cluster(100000), 13);
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 13)[0], 200000);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
offset = wasm.mesh_values(22 * 2);
view = new Float64Array(wasm.memory.buffer, offset, 44);
view.set([...body, ...body]);
assert.equal(wasm.inertia_from_cluster(100001), -1);
assert.equal(wasm.inertia_from_cluster(3), -1);
assert.equal(wasm.inertia_from_cluster(0), -1);
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 44)[21], 2);
offset = wasm.mesh_values(13);
view = new Float64Array(wasm.memory.buffer, offset, 13);
view.set([1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0, NaN]);
assert.equal(wasm.inertia_translate(), -1);
assert.ok(Number.isNaN(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 13)[12]));
console.log(`core-mass-properties: ${rows.length} rows, largest relative error ${worst}`);
