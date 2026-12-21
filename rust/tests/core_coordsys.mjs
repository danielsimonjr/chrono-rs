// Raw coordinate transforms and mixed frame operations from ChCoordsys.h.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCoordsysOps } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createCoordsysOps(module);
const csv = await readFile(new URL("core-coordsys.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const pose = f => [...f.position, ...f.rotation];
const load = w => [...w.force, ...w.torque];
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-13,
        "output " + i + " = " + x + " vs " + expected[i]));
}
assert.equal(rows.length, 8);
for (const row of rows) {
    assert.equal(row.length, 125);
    const a = m.fromComponents(Float64Array.from(row.slice(0, 7)));
    const b = { position: row.slice(7, 10), orientation: row.slice(10, 14) };
    assert.deepEqual(m.components(a), row.slice(0, 7));
    assert.deepEqual(pose(m.toFrame(b)), row.slice(7, 14));
    const point = row.slice(14, 17), w = { force: row.slice(17, 20), torque: row.slice(20, 23) };
    const flat = m.force2D(a), frame = m.fromAngleAxis(point, row[26], row.slice(23, 26));
    const results = [
        ...pose(flat), ...m.transformPoint(flat, point),
        ...pose(m.fromAngleAxis(a.position, row[26], row.slice(23, 26))),
        ...m.transformPoint(a, point), ...m.inverseTransformPoint(a, point),
        ...m.transformDirection(a, point), ...m.inverseTransformDirection(a, point),
        ...load(m.transformWrench(a, w)), ...load(m.inverseTransformWrench(a, w)),
        ...pose(m.compose(a, b)), ...pose(m.followedBy(a, b)),
        ...pose(m.inverseTransformCoordsys(a, b)), ...pose(m.translated(a, point)),
        ...pose(m.rotated(a, b.orientation)), ...m.transformRotation(a, b.orientation),
        Number(m.equals(a, b)), Number(m.equalsWithin(a, b, 0.25)),
        Number(m.allLessEqual(a, b)), Number(m.allLessEqual(b, a)),
        ...pose(m.inFrame(frame, a)), ...pose(m.transformFrame(b, frame)),
    ];
    near(results, row.slice(27));
    assert.deepEqual(m.followedBy(a, b), m.compose(b, a));
}

const zero = m.fromComponents(Array(7).fill(0));
const unit = m.fromComponents([0, 0, 1, .5, .5, .5, .5]);
const flat = m.force2D(unit);
assert.deepEqual(pose(unit), [0, 0, 1, .5, .5, .5, .5]);
assert.deepEqual(pose(flat), [0, 0, 0, .5, 0, 0, .5]);
near(m.transformPoint(flat, [1, 0, 0]), [-.5, .5, 0]);
near(m.transformPoint(zero, [1, 2, 3]), [-1, -2, -3]);
assert.equal(m.equalsWithin(unit, unit, 0), false);
for (const invalid of [
    () => m.toFrame(zero), () => m.transformFrame(flat, unit), () => m.inFrame(flat, unit),
    () => m.fromComponents([0, 0, 0]), () => m.fromComponents([0, 0, 1, Infinity, 0, 0, 0]),
    () => m.force2D(null), () => m.force2D({ ...unit, orientation: unit.rotation }),
    () => m.fromAngleAxis(unit.position, 2, zero.position), () => m.equalsWithin(unit, unit, -1),
    () => m.transformPoint({ ...unit, rotation: [Number.MAX_VALUE, 0, 0, 0] }, [1, 0, 0]),
]) assert.throws(invalid, RangeError);

// Failed raw operations must not overwrite the input.
const { exports: wasm } = await WebAssembly.instantiate(module);
const start = wasm.mesh_values(7);
new Float64Array(wasm.memory.buffer, start, 7).set(pose(flat));
for (const mode of [5, 6, 7, 8, 9, 10, 11, 12, 13, 15, 16, 17, 18, 19, 20, 21, 22, 23, 99]) {
    assert.equal(wasm.coordsys_op(mode), 0);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, start, 7)), pose(flat));
}
assert.equal(wasm.coordsys_op(1), 7);
