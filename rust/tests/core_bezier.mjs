// C++ control polygons, distance bracketing and ChBezierCurveTracker.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadBezierArchive, parsePath } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "core-bezier.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 70);
let peak = 0;
for (let id = 0; id < 6; id++) {
    const file = `core-bezier-${id}.json`;
    const json = await read(file);
    const closed = id === 1 || id >= 4;
    const loaded = await loadBezierArchive(module, json, closed);
    assert.equal(loaded.name, "guide");
    const saved = loaded.toJson();
    assert.deepEqual(JSON.parse(saved), JSON.parse(json));
    if (output) await writeFile(join(output, file), saved);
    const curve = await loadBezierArchive(module, saved, closed);
    assert.equal(curve.closed, closed);
    assert.equal(curve.segmentCount, [3, 4, 2, 1, 3, 3][id]);
    assert.equal(curve.pointCount, curve.segmentCount + 1);
    const knots = curve.knots();
    assert.equal(knots.length, curve.pointCount);
    const fields = JSON.parse(json).guide;
    const xyz = p => [p.x, p.y, p.z];
    assert.deepEqual(knots, fields.m_points.map((p, i) =>
        [xyz(p), xyz(fields.m_inCV[i]), xyz(fields.m_outCV[i])]));
    const polygon = await parsePath(module, curve.toText());
    assert.deepEqual(polygon.knots(), knots);
    if (id === 4) assert.equal(curve.seedSegment(knots.at(-1)[0]), 2);
    let segment = curve.seedSegment(knots[0][0]);
    for (const row of rows.filter(r => r[0] === id)) {
        const [, i, t] = row;
        assert.equal(row.length, 37);
        const query = row.slice(3, 6);
        const local = curve.sampleSegment(i, t);
        const projection = curve.projectSegment(i, query);
        const tracked = curve.trackSegment(segment, query);
        segment = tracked.segment;
        assert.equal(tracked.flag, row[23]);
        const actual = [...curve.sample(row[6]).position, ...local.position, ...local.derivative,
            ...local.secondDerivative, projection.t, ...projection.position, tracked.flag,
            ...tracked.position, tracked.curvature, ...tracked.axes.flat()];
        assert.equal(actual.length, 30);
        actual.forEach((v, j) => {
            const e = Math.abs(v - row[j + 7]);
            assert.ok(e < 1e-12, `case ${id} segment ${i} column ${j + 7} ${v} vs ${row[j + 7]}`);
            peak = Math.max(peak, e);
        });
    }
    curve.setPoints(knots.slice(0, 2));
    assert.equal(curve.closed, closed);
    assert.equal(curve.segmentCount, 1);
    const replaced = curve.toJson("δ path");
    const copy = await loadBezierArchive(module, replaced, closed);
    assert.equal(copy.name, "δ path");
    assert.deepEqual(copy.knots(), knots.slice(0, 2));
    for (const invalid of [[], knots.slice(0, 1), [knots[0], []], [knots[0], [[0, 0, NaN], ...knots[1].slice(1)]]]) {
        assert.throws(() => curve.setPoints(invalid), RangeError);
    }
    assert.equal(curve.toJson("δ path"), replaced);
    for (const fn of [
        () => curve.toJson(""), () => curve.toJson("x".repeat(1025)), () => curve.toJson("\ud800"),
        () => curve.sampleSegment(1, 0), () => curve.sampleSegment(0, NaN),
        () => curve.projectSegment(2 ** 32, [1, 2, 3]), () => curve.trackSegment(0, [1, 2]),
        () => curve.seedSegment([Infinity, 0, 0]),
    ]) assert.throws(fn, RangeError);
}

const json = await read("core-bezier-0.json");
for (const change of [
    c => c.m_points.pop(), c => c.m_inCV.push(c.m_inCV[0]), c => c.m_paramTol = 0,
    c => c.m_points[1].z = "0", c => c.m_closed = true,
    c => c._version_N6chrono13ChBezierCurveE = 1,
    c => delete c.m_points[0]._version_N6chrono9ChVector3IdEE,
]) {
    const obj = JSON.parse(json);
    change(obj.guide);
    await assert.rejects(loadBezierArchive(module, JSON.stringify(obj)), RangeError);
}
await assert.rejects(loadBezierArchive(module, json, 1), RangeError);
const line = await parsePath(module, "2 3\n0 0 0\n3 0 0");
assert.deepEqual(line.knots(), [[[0, 0, 0], [0, 0, 0], [1, 0, 0]], [[3, 0, 0], [2, 0, 0], [3, 0, 0]]]);
assert.deepEqual((await loadBezierArchive(module, line.toJson())).knots(), line.knots());
console.log(`ChBezierCurve and tracker, six C++ archives, max error ${peak}`);
