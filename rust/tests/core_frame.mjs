// Standalone static poses and wrench transforms from ChFrame.h.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFrameOps } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const m = await createFrameOps(module);
const csv = await readFile(new URL("core-frame.csv", import.meta.url), "utf8");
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
    assert.equal(row.length, 126);
    const a = { position: row.slice(0, 3), rotation: row.slice(3, 7) };
    const b = { position: row.slice(7, 10), orientation: Float64Array.from(row.slice(10, 14)) };
    const point = row.slice(14, 17), w = { force: row.slice(17, 20), torque: row.slice(20, 23) };
    const matrix = m.rotationMatrix(a);
    const { angle, axis } = m.angleAxis(a);
    const results = [
        ...matrix.flat(), angle, ...axis,
        ...pose(m.fromRotationMatrix(a.position, matrix)),
        ...pose(m.fromAngleAxis(a.position, row[26], row.slice(23, 26))),
        ...m.transformPoint(a, point), ...m.inverseTransformPoint(a, point),
        ...m.transformDirection(a, point), ...m.inverseTransformDirection(a, point),
        ...load(m.transformWrench(a, w)), ...load(m.inverseTransformWrench(a, w)),
        ...pose(m.compose(a, b)), ...pose(m.followedBy(a, b)),
        ...pose(m.inverseTransformFrame(a, b)), ...pose(m.inverse(a)), ...pose(m.translated(a, point)),
        ...pose(m.rotated(a, b.orientation)), ...m.transformRotation(a, b.orientation),
        Number(m.equals(a, b)), Number(m.equalsWithin(a, b, 0.25)),
    ];
    near(results, row.slice(27));
    near(load(m.inverseTransformWrench(a, m.transformWrench(a, w))), load(w));
    near(load(m.transformWrench(a, m.transformWrench(b, w))), load(m.transformWrench(m.compose(a, b), w)));
    near(pose(m.inverseTransformFrame(a, m.compose(a, b))), [...b.position, ...b.orientation]);
    assert.deepEqual(m.followedBy(a, b), m.compose(b, a));
}

const origin = [0, 0, 0], unit = [1, 0, 0, 0], id = { position: origin, rotation: unit };
const offset = m.translated(id, [2, 0, 0]);
const wrench = { force: [0, 3, 0], torque: [0, 0, 1] };
near(load(m.transformWrench(offset, wrench)), [0, 3, 0, 0, 0, 7]);
near(load(m.inverseTransformWrench(offset, wrench)), [0, 3, 0, 0, 0, -5]);
assert.equal(m.equalsWithin(id, id, 0), false);
assert.equal(m.equalsWithin(id, { ...id, rotation: [-1, 0, 0, 0] }, 0.01), false);
assert.deepEqual(m.normalized({ ...id, rotation: [0, 0, 0, 0] }), id);
assert.deepEqual(m.normalized({ ...id, rotation: [4, 0, 0, 0] }), id);
for (const invalid of [
    () => m.inverse(null), () => m.inverse({}), () => m.inverse({ ...id, orientation: unit }),
    () => m.inverse({ ...id, position: [0, 1, Infinity] }), () => m.compose(id, { ...id, rotation: [2, 0, 0, 0] }),
    () => m.fromRotationMatrix(origin, [[-1, 0, 0], [0, 1, 0], [0, 0, 1]]),
    () => m.fromRotationMatrix(origin, [unit, unit, unit]), () => m.fromAngleAxis(origin, 2, origin),
    () => m.rotated(id, [0, 0, 0, 0]), () => m.translated(id, [0, "1", 0]),
    () => m.equalsWithin(id, id, -1), () => m.transformWrench(id, { force: origin }),
    () => m.transformWrench(offset, { ...wrench, force: [0, Number.MAX_VALUE, 0] }),
]) assert.throws(invalid, RangeError);

// A rejected raw query must leave the frame in the caller's input buffer.
const { exports: wasm } = await WebAssembly.instantiate(module);
const start = wasm.mesh_values(7);
new Float64Array(wasm.memory.buffer, start, 7).set(pose(offset));
for (const mode of [1, 5, 7, 9, 10, 11, 12, 13, 15, 16, 17, 18, 19, 99]) {
    assert.equal(wasm.frame_op(mode), 0);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, start, 7)), pose(offset));
}
assert.equal(wasm.frame_op(14), 7);
