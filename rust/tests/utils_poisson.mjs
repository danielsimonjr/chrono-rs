// Replay utils-poisson.csv (ChSampler, ChPDSampler, ChPDGrid, ChPDLayerSamplerBox and sampleTruncatedDist) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPoissonGrid, createRandomEngine, createSampler, samplePoints, samplePoissonLayers } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("utils-poisson.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(l => l.split(",").map(Number));
const NAMES = ["grid", "hcp", "poisson"];
// Relative to max(1, |C++|), double and float. The sine and cosine of Wasm can differ from those of the C library in the
// last digit, and the difference grows along a chain of points.
const TOLERANCE = [1e-13, 1e-5];
const largest = [0, 0];

function compare(points, expected, single) {
    assert.equal(points.length, expected.length);
    points.forEach((p, i) => p.forEach((v, k) => {
        const e = expected[i][3 + k];
        largest[single] = Math.max(largest[single], Math.abs(v - e) / Math.max(1, Math.abs(e)));
    }));
    assert.ok(largest[single] <= TOLERANCE[single], `${largest[single]} in case ${expected[0][1]}`);
}

let calls = 0, count = 0, sampler, state = 1;
for (let i = 0; i < rows.length; i++) {
    const r = rows[i];
    if (r[0] !== 0 && r[0] !== 3) continue;
    const single = r[2], result = rows[i + 1], expected = rows.slice(i + 2, i + 2 + result[3]);
    count += expected.length;
    calls++;
    if (r[0] === 3) {
        compare(await samplePoissonLayers(module, { center: r.slice(3, 6), halfDimensions: r.slice(6, 9), diameter: r[9],
            paddingFactor: r[10], single: !!single }), expected, single);
        continue;
    }
    const [, , , kind, separation, pointsPerIteration, seed, call, code, cx, cy, cz, a, b, c] = r;
    const volume = code === 0 ? { box: [a, b, c] } : code === 1 ? { sphere: a }
        : { cylinder: a, halfHeight: b, axis: "xyz"[code - 2] };
    if (call === 0) {
        sampler = await createSampler(module, { sampler: NAMES[kind], separation, pointsPerIteration, single: !!single,
            compiledQuirks: true, ...seed >= 0 && { seed } });
        // One engine for the whole C++ run; each object here has its own.
        if (kind !== 2) sampler.engine.seed(state);
        assert.equal(sampler.samplingType, NAMES[kind]);
    }
    const points = sampler.sample({ center: [cx, cy, cz], volume });
    compare(points, expected, single);
    state = sampler.engine.state();
    assert.equal(state, result[4], `engine of case ${r[1]}`);
    if (kind === 2 && !single && !result[2] && pointsPerIteration === 30) {
        assert.deepEqual(await samplePoints(module, { sampler: "poisson", center: [cx, cy, cz], volume, separation,
            seed: Math.max(seed, 0) }), points);
    }
    if ([12, 28].includes(r[1]) && call === 1) {
        const plain = await createSampler(module, { sampler: "poisson", separation, single: !!single, seed: 11 });
        const first = rows.find(q => q[0] === 0 && q[1] === r[1]);
        plain.sample({ center: first.slice(9, 12), volume: { box: first.slice(12, 15) } });
        assert.notDeepEqual(plain.sample({ center: [cx, cy, cz], volume }), points);
    }
}
assert.equal(calls, 42);

let values = 0;
for (const [, single, seed, mean, stddev, min, max, ...expected] of rows.filter(r => r[0] === 4)) {
    const engine = await createRandomEngine(module, seed);
    const drawn = engine.sampleTruncated({ mean, stddev, min, max, count: 40, single: !!single });
    drawn.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) <= (single ? 1e-6 : 1e-14), `${v} ${expected[i]}`));
    values += drawn.length;
    const before = engine.state();
    for (const bad of [{ mean, stddev: 0, min, max }, { mean, stddev, min: 90, max: 91 }, { mean, stddev, min, max, count: 4097 }]) {
        assert.throws(() => engine.sampleTruncated(bad), RangeError);
    }
    assert.throws(() => engine.seed(-1), RangeError);
    assert.equal(engine.state(), before);
}
assert.equal(values, 160);

for (const [, kind, before, after, sum] of rows.filter(r => r[0] === 5)) {
    for (const compiledQuirks of [false, true]) {
        const s = await createSampler(module, { sampler: NAMES[kind], separation: before, compiledQuirks });
        assert.equal(s.getSeparation(), before);
        s.setSeparation(0.5);
        assert.equal(s.getSeparation(), compiledQuirks ? after : 0.5);
        for (const bad of [0, -1, NaN]) assert.throws(() => s.setSeparation(bad), RangeError);
        assert.deepEqual(s.getSpacing(), [0.5, 0.5, 0.5]);
        const total = s.sample({ center: [1, 0, 0], volume: { box: [1, 1, 1] } }).reduce((t, p) => t + p[0], 0);
        assert.ok(Math.abs(total - sum) < 1e-12);
    }
}

const spaced = await createSampler(module, { sampler: "grid", separation: [0.5, 0.25, 1] });
assert.deepEqual(spaced.getSpacing(), [0.5, 0.25, 1]);

const expected = rows.find(r => r[0] === 6);
for (const compiledQuirks of [false, true]) {
    const grid = await createPoissonGrid(module);
    grid.resize([3, 4, 5]);
    grid.setCellPoint([0, 0, 1], [1, 2, 3]);
    grid.setCellPoint([1, 2, 3], [4, 5, 6]);
    assert.deepEqual(grid.cellPoint([1, 2, 3]), [4, 5, 6]);
    assert.throws(() => grid.setCellPoint([3, 0, 0], [1, 1, 1]), RangeError);
    assert.throws(() => grid.resize([1 << 20, 2, 1]), RangeError);
    assert.deepEqual(grid.dimensions(), [3, 4, 5]);
    grid.resize([4, 5, 6], { compiledQuirks });
    assert.deepEqual(grid.dimensions(), expected.slice(1, 4));
    [[0, 0, 1], [1, 2, 3], [1, 0, 3], [3, 4, 5], [0, 0, 0]].forEach((cell, i) => {
        const [x, y, z, empty] = expected.slice(4 + 4 * i);
        const e = compiledQuirks && !empty ? [x, y, z] : null;
        assert.deepEqual(grid.cellPoint(cell), e);
        assert.equal(grid.isCellEmpty(cell), e === null);
    });
    assert.ok(grid.isCellEmpty([-1, 0, 0]) && grid.isCellEmpty([0, 5, 0]));
}

// Rejections, and the memory of the largest grid and of a cloud near the limit of 2^16 cells.
for (const bad of [{ sampler: "poisson", separation: 0 }, { sampler: "poisson", separation: 0.1, pointsPerIteration: 0 },
    { sampler: "poisson", separation: 0.1, seed: 0.5 }, { sampler: "other", separation: 0.1 }, { sampler: "hcp", separation: [1, 2, 3] }]) {
    await assert.rejects(() => createSampler(module, bad), RangeError);
}
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.pd_grid_resize(1024, 1024, 1, 0), 1);
assert.equal(wasm.pd_grid_resize(1024, 1025, 1, 0), 0);
assert.equal(wasm.sampler_create(2, 0.09, 0, 0, 30, 0), 1);
assert.ok(wasm.sampler_sample(0, 0, 0, 0, 0.95, 0.95, 0.95) > 3 * 3000);
const before = wasm.random_engine_state();
assert.equal(wasm.sampler_sample(0, 0, 0, 0, 1, 1, 1), -1);
assert.equal(wasm.random_engine_state(), before);
// The attempts count with the cells: 65536 for each point leave 30 cells, 60 leave 2^15.
for (const [ppi, separation, half, more] of [[65536, 1, 0.3, 0.33], [60, 0.1, 0.85, 0.87]]) {
    assert.equal(wasm.sampler_create(2, separation, 0, 0, ppi, 0), 1);
    assert.ok(wasm.sampler_sample(0, 0, 0, 0, half, half, half) > 0);
    const state = wasm.random_engine_state();
    assert.equal(wasm.sampler_sample(0, 0, 0, 0, more, more, more), -1);
    assert.equal(wasm.random_engine_state(), state);
}
// One draw in 36000 lies in this range: a few values pass, the largest count is refused.
wasm.random_engine_seed(1);
assert.equal(wasm.random_truncated(0, 0, 1, 3.9, 4.1, 8), 8);
const drawn = wasm.random_engine_state();
for (const single of [0, 1]) assert.equal(wasm.random_truncated(single, 0, 1, 3.9, 4.1, 4096), -1);
assert.equal(wasm.random_engine_state(), drawn);
// The largest count with a common range.
assert.equal(wasm.random_truncated(0, 0, 1, 2, 3, 4096), 4096);
assert.equal(wasm.random_truncated(0, 0, 1, 2, 3, 4097), -1);
// Volumes that hold too many points for each sampler and shape: refused at once.
for (const kind of [0, 1, 2]) {
    assert.equal(wasm.sampler_create(kind, 0.1, ...(kind === 0 ? [0.1, 0.1] : [0, 0]), 30, 0), 1);
    const state = wasm.random_engine_state();
    for (const huge of [1e3, 1e30, 1e300, Infinity, NaN]) {
        for (const shape of [0, 1, 2, 3, 4]) assert.equal(wasm.sampler_sample(shape, 0, 0, 0, huge, huge, huge), -1);
    }
    assert.equal(wasm.random_engine_state(), state);
}
const memory = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(memory < 96, `${memory} MiB`);
await assert.rejects(() => samplePoissonLayers(module, { halfDimensions: [1, 1, 1], diameter: 0.01 }), RangeError);
await assert.rejects(() => samplePoissonLayers(module, { halfDimensions: [1, 1, 1], diameter: 0 }), RangeError);
console.log(`utils_poisson: ${calls} calls, ${count} points, largest error ${largest[0].toExponential(3)} double, `
    + `${largest[1].toExponential(3)} float, largest memory ${memory.toFixed(1)} MiB`);
