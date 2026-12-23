// Replay of ChFilterRadarProcess::Apply through Wasm, from the table of
// src/tests/rust/radar-process.sh. Tolerance in f32 steps, as in
// radar_process.rs: 2 steps for a coordinate (glibc's cosf and sinf are not
// always correctly rounded), 2 steps of the mean absolute member coordinate
// for a centroid, none for velocities and amplitudes. Orders and counts must
// match exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { processRadarReturns, radarDbscan } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("radar-process.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const [POINT_STEPS, MEAN_STEPS] = [2, 2];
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

let [checked, largest, largestMean] = [0, 0, 0];
// Key of an f32 on a line where neighbouring values differ by one.
const key = (v, what) => {
    assert.equal(f(v), v, `${what}: ${v} is not an f32 value`);
    const bits = new Int32Array(Float32Array.of(v).buffer)[0];
    return bits < 0 ? -2147483648 - bits : bits;
};
const steps = (a, b, limit, what) => {
    const n = Math.abs(key(a, what) - key(b, what));
    assert.ok(n <= limit, `${what}: ${a} vs ${b}, ${n} f32 steps`);
    return n;
};
// The difference of two sums in f32 steps of `scale`.
const scaled = (a, b, scale, what) => {
    const step = 2 ** Math.floor(Math.log2(2 ** -23 * Math.max(f(scale), 2 ** -126)));
    const n = Math.abs(a - b) / step;
    assert.ok(n <= MEAN_STEPS, `${what}: ${a} vs ${b}, ${n} steps of ${scale}`);
    return n;
};
for (const [, s, count, invalid, clusterCount] of rows.filter(r => r[0] === 0)) {
    const out = await processRadarReturns(source, scan(s), { compiledQuirks: true });
    assert.deepEqual([out.points.length, out.invalid, out.clusters.length], [count, invalid, clusterCount], `scan ${s}`);
    for (const r of rows.filter(r => r[0] === 1 && r[1] === s)) {
        const p = out.points[r[2]];
        assert.equal(p.ray, r[3], `member order of scan ${s}`);
        const what = `scan ${s} slot ${r[2]}`;
        p.position.forEach((v, k) => { largest = Math.max(largest, steps(v, r[4 + k], POINT_STEPS, what)); });
        steps(p.velocity[0], r[7], 0, what);
        steps(p.velocity[1], r[8], 0, what);
        steps(p.amplitude, r[10], 0, what);
        assert.equal(p.cluster, r[9]);
        checked++;
    }
    for (const r of rows.filter(r => r[0] === 2 && r[1] === s)) {
        const c = out.clusters[r[2]];
        const what = `scan ${s} cluster ${r[2]}`;
        const members = rows.filter(m => m[0] === 1 && m[1] === s && m[9] === r[2] + 1);
        c.centroid.forEach((v, k) => {
            const scale = members.reduce((sum, m) => sum + Math.abs(m[4 + k]), 0) / members.length;
            largestMean = Math.max(largestMean, scaled(v, r[3 + k], scale, what));
        });
        [...c.velocity, c.amplitude].forEach((v, k) => steps(v, r[6 + k], 0, what));
        checked++;
    }
}
assert.equal(checked, rows.filter(r => r[0] === 1 || r[0] === 2).length);

// Rejections: settings, a miss with backscatter, a non-finite velocity and too many returns.
const s0 = scan(0);
for (const options of [{ epsilon: 0 }, { epsilon: NaN }, { minNeighbors: 0 }, { minNeighbors: 2 ** 21 + 1 }]) {
    await assert.rejects(processRadarReturns(source, s0, options), RangeError);
}
// Scan 6: the inclusive default also keeps return 2, at exactly 1 m in front
// of the plane of return 0, which the compiled tree skips.
{
    const inclusive = await processRadarReturns(source, scan(6));
    assert.deepEqual(inclusive.points.map(p => p.ray), [1, 2]);
    assert.deepEqual([inclusive.invalid, inclusive.clusters.length, inclusive.clusters[0].count], [1, 1, 2]);
    const compiled = await processRadarReturns(source, scan(6), { compiledQuirks: true });
    assert.deepEqual(compiled.points.map(p => p.ray), [1]);
    await assert.rejects(processRadarReturns(source, scan(6), { compiledQuirks: "yes" }), RangeError);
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
// The export behind a radar frame's process() has the same cap of 2^18
// returns: rows of misses (9 values, body -1) straight into the export.
{
    const { exports: raw } = await instantiate(source);
    const rowsOfMisses = count => {
        const offset = raw.mesh_values(9 * count) >>> 0;
        assert.notEqual(offset, 0);
        const view = new Float64Array(raw.memory.buffer, offset, 9 * count);
        for (let i = 0; i < count; i++) view[9 * i + 7] = -1;
    };
    rowsOfMisses(2 ** 18 + 1);
    assert.equal(raw.radar_process(1, 1, 0), 0);
    rowsOfMisses(2 ** 18);
    assert.equal(raw.radar_process(1, 1, 2), 0);
    assert.equal(raw.radar_process(1, 1, 0), 3);
}
console.log(`${checked} rows, largest error ${largest} f32 steps, ${largestMean} steps of the mean`);

// DBSCAN::Run on the ten points of the generator, including an empty input
// and a zero minimum, which return FAILED and no cluster in C++.
const line = Array.from({ length: 9 }, (_, i) => [0.5 * (i % 5), Math.floor(i / 5), 0]).concat([[0.5, 0, 0]]);
// Case 7: point 1 at exactly epsilon behind the plane x = 0 of point 0 as seen
// from point 2. The compiled tree drops it, the inclusive default keeps it, as
// point 8 of the second line in cases 0 and 1.
const plane = [[0, 5, 5], [0, 0, 0], [-1, 0, 0]];
const dbscanCases = rows.filter(r => r[0] === 4);
assert.equal(dbscanCases.length, 8);
for (const [, c, epsilon, minimum, , count] of dbscanCases) {
    const points = c === 4 ? [] : c === 7 ? plane : line;
    const clusters = await radarDbscan(source, points, { epsilon, minimum, compiledQuirks: true });
    assert.equal(clusters.length, count, `case ${c}`);
    const expected = rows.filter(r => r[0] === 5 && r[1] === c).map(r => r.slice(2));
    assert.deepEqual(clusters.flatMap((m, k) => m.map((p, j) => [k, j, p])), expected, `case ${c}`);
    const inclusive = await radarDbscan(source, points, { epsilon, minimum });
    const documented = { 0: [[0, 9, 1, 2, 3, 4], [5, 6, 7, 8]], 1: [[0, 9, 1, 2, 3], [6, 7]], 7: [[1, 2]] };
    assert.deepEqual(inclusive, documented[c] ?? clusters, `case ${c}`);
    if (c in documented) assert.notDeepEqual(inclusive, clusters, `case ${c}`);
}
await assert.rejects(radarDbscan(source, plane, { compiledQuirks: 1 }), RangeError);
await assert.rejects(radarDbscan(source, line, { epsilon: NaN }), RangeError);
await assert.rejects(radarDbscan(source, Array(2 ** 18 + 1).fill([0, 0, 0])), RangeError);
