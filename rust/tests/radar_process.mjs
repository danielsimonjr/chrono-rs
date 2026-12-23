// Replay of ChFilterRadarProcess::Apply through Wasm, from the table of
// src/tests/rust/radar-process.sh. Tolerance: four f32 steps relative to the
// larger of the value and one, as in radar_process.rs (glibc's cosf and sinf
// are not always correctly rounded). Orders and counts must match exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { processRadarReturns, radarDbscan } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("radar-process.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 4 * 2 ** -23;
const f = Math.fround;
// Keep the memory of the last instance that processRadarReturns creates.
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};

const hit = (range, azimuth, elevation, velocity, rcs, id) =>
    ({ range, azimuth, elevation, velocity, rcs, body: Math.floor(Math.max(0, id)) });

// Input() of the generator in float arithmetic.
function input(scan, i) {
    let [body, step] = [0, 0.125];
    if (scan === 2) [body, step] = [i % 4, 1];
    if (scan === 4) body = i % 2 === 0 ? 1 : 3;
    const range = f(f(2 + f((i % 50) * step)) + f(20 * body));
    const azimuth = f(((i * 7919) % 601 - 300) * f(0.001));
    const elevation = f(((i * 104729) % 201 - 100) * f(0.002));
    const velocity = [f(f((i % 13) * 0.5) - 3), (i % 7) - 3, i];
    const rcs = scan === 2 && i % 11 === 0 ? 0 : f((1 + i % 5) * 0.25);
    const id = scan === 2 ? body - 1 + 0.5 : body;
    return hit(range, azimuth, elevation, velocity, rcs, id);
}

function scan(s) {
    const listed = rows.filter(r => r[0] === 3 && r[1] === s);
    if (listed.length) return listed.map(r => hit(r[3], r[4], r[5], r.slice(6, 9), r[9], r[10]));
    return Array.from({ length: [0, 0, 600, 10000, 40001, 50000][s] }, (_, i) => input(s, i));
}

let [checked, largest] = [0, 0];
const close = (a, b, what) => {
    const error = Math.abs(a - b) / Math.max(Math.abs(b), 1);
    assert.ok(error <= TOLERANCE, `${what}: ${a} vs ${b}`);
    largest = Math.max(largest, error);
};
for (const [, s, count, invalid, clusterCount] of rows.filter(r => r[0] === 0)) {
    const out = await processRadarReturns(source, scan(s));
    assert.deepEqual([out.points.length, out.invalid, out.clusters.length], [count, invalid, clusterCount], `scan ${s}`);
    for (const r of rows.filter(r => r[0] === 1 && r[1] === s)) {
        const p = out.points[r[2]];
        assert.equal(p.ray, r[3], `member order of scan ${s}`);
        [...p.position, p.velocity[0], p.velocity[1]].forEach((v, k) => close(v, r[4 + k], `scan ${s} slot ${r[2]}`));
        assert.equal(p.cluster, r[9]);
        checked++;
    }
    for (const r of rows.filter(r => r[0] === 2 && r[1] === s)) {
        const c = out.clusters[r[2]];
        [...c.centroid, ...c.velocity, c.amplitude].forEach((v, k) => close(v, r[3 + k], `scan ${s} cluster ${r[2]}`));
        checked++;
    }
}
assert.equal(checked, rows.filter(r => r[0] === 1 || r[0] === 2).length);

// Rejections: settings, a miss with backscatter, a non-finite velocity and too many returns.
const s0 = scan(0);
for (const options of [{ epsilon: 0 }, { epsilon: NaN }, { minNeighbors: 0 }, { minNeighbors: 2 ** 21 + 1 }]) {
    await assert.rejects(processRadarReturns(source, s0, options), RangeError);
}
await assert.rejects(processRadarReturns(source, [{ ...s0[0], body: null }]), RangeError);
await assert.rejects(processRadarReturns(source, [{ ...s0[0], velocity: [Infinity, 0, 0] }]), RangeError);
// One bin of returns 3 m apart along the axis, sampled to a tenth.
const many = Array.from({ length: 2 ** 18 + 1 }, (_, i) => hit(1 + 3 * i, 0, 0, [0, 0, 0], 1, 0));
await assert.rejects(processRadarReturns(source, many), RangeError);
const largestCall = await processRadarReturns(source, many.slice(1));
assert.deepEqual([largestCall.points.length, largestCall.invalid], [0, Math.floor(2 ** 18 * 0.1)]);
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
assert.deepEqual(await processRadarReturns(source, []), { invalid: 0, points: [], clusters: [] });
console.log(`${checked} rows, largest relative error ${largest}`);

// DBSCAN::Run on the ten points of the generator, including an empty input
// and a zero minimum, which return FAILED and no cluster in C++.
const line = Array.from({ length: 9 }, (_, i) => [0.5 * (i % 5), Math.floor(i / 5), 0]).concat([[0.5, 0, 0]]);
for (const [, c, epsilon, minimum, , count] of rows.filter(r => r[0] === 4)) {
    const clusters = await radarDbscan(source, c === 4 ? [] : line, { epsilon, minimum });
    assert.equal(clusters.length, count, `case ${c}`);
    const expected = rows.filter(r => r[0] === 5 && r[1] === c).map(r => r.slice(2));
    assert.deepEqual(clusters.flatMap((m, k) => m.map((p, j) => [k, j, p])), expected, `case ${c}`);
}
await assert.rejects(radarDbscan(source, line, { epsilon: NaN }), RangeError);
await assert.rejects(radarDbscan(source, Array(2 ** 18 + 1).fill([0, 0, 0])), RangeError);
