// ChVisualShapeSegment, ChVisualShapeSpring and ChVisualShapeRotSpring through Wasm, against
// src/tests/rust/assets-point-point.sh.
// node rust/tests/assets_point_point.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAssetShapes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const rows = (await readFile(new URL("assets-point-point.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const shapes = await createAssetShapes(module);
const { pointPoint } = shapes;
// Quaternion rotations differ from ChQuaternion::Rotate in the last bits.
const TOLERANCE = 1e-12;
let largest = 0;
const compare = (segments, row) => {
    assert.equal(segments.length, row[0]);
    segments.forEach(([a, b], i) => {
        const e = row.slice(1 + 6 * i, 7 + 6 * i);
        const d = Math.max(...[...a, ...b].map((x, j) => Math.abs(x - e[j])));
        largest = Math.max(largest, d);
        assert.ok(d < TOLERANCE, `segment ${i}: ${d}`);
    });
};

let key = "", shape;
for (const r of rows) {
    const [, kind, radius, resolution, turns, disabled] = r;
    const next = [kind, radius, resolution, disabled].join();
    if (kind === 2) {
        if (next !== key) {
            shape = pointPoint.createRotSpring(radius, resolution);
            assert.equal(shape.getRadius(), radius);
            assert.equal(shape.getResolution(), resolution);
        }
        key = next;
        shape.update(r[6]);
        compare(shape.segments(), r.slice(25));
        continue;
    }
    if (next !== key) {
        if (kind === 0) {
            shape = pointPoint.createSegment();
        } else {
            shape = pointPoint.createSpring(radius, resolution, turns);
            shape.setGeometryUpdatesDisabled(disabled === 1);
            assert.deepEqual([shape.getRadius(), shape.getResolution(), shape.getTurns()], [radius, resolution, turns]);
        }
        assert.equal(shape.isMutable(), true);
        key = next;
    }
    shape.update(r.slice(6, 9), r.slice(9, 12), { position: r.slice(12, 15), rotation: r.slice(15, 19) });
    assert.deepEqual(shape.getPoint1Abs(), r.slice(19, 22));
    assert.deepEqual(shape.getPoint2Abs(), r.slice(22, 25));
    compare(shape.segments(), r.slice(25));
}
console.log(`assets-point-point: ${rows.length} updates, largest error ${largest} m`);

// Defaults, rejections with the shape unchanged, and the size limit.
const spring = pointPoint.createSpring();
assert.deepEqual([spring.getRadius(), spring.getResolution(), spring.getTurns()], [0.05, 65, 5]);
assert.deepEqual(spring.segments(), [[[0, 0, 0], [0, 0, 0]]]);
spring.update([0, 0, 0], [1, 0, 0]);
const before = spring.segments();
assert.throws(() => spring.update([NaN, 0, 0], [1, 0, 0]), RangeError);
assert.throws(() => spring.update([0, 0], [1, 0, 0]), RangeError);
assert.deepEqual(spring.segments(), before);
assert.throws(() => pointPoint.createSpring(0.1, 1.5), RangeError);
assert.throws(() => pointPoint.createSpring(NaN), RangeError);
assert.deepEqual(spring.segments(), before);
assert.throws(() => pointPoint.createSpring(0.1, (1 << 18) + 1), RangeError);
assert.throws(() => pointPoint.createRotSpring(0.1, -1), RangeError);
const segment = pointPoint.createSegment();
assert.throws(() => segment.update([0, 0, 0], [1, 0, 0], { position: [0, 0, Infinity], rotation: [1, 0, 0, 0] }), RangeError);
const largestSpring = pointPoint.createSpring(0.1, 1 << 18, 3);
largestSpring.update([0, 0, 0], [1, 2, 3]);
assert.equal(largestSpring.segments().length, 1 << 18);
assert.ok(shapes.memoryBytes() < 96 * 1024 * 1024, `${shapes.memoryBytes()}`);
const rot = pointPoint.createRotSpring(0.5, 8);
rot.update(1);
const spiral = rot.segments();
assert.throws(() => rot.update(NaN), RangeError);
assert.deepEqual(rot.segments(), spiral);
// Points that overflow in the frame of the shape, and a spiral that does.
const far = pointPoint.createSegment();
far.update([1, 2, 3], [4, 5, 6]);
const kept = far.segments();
assert.throws(() => far.update([1.7e308, 0, 0], [0, 0, 0], { position: [-1.7e308, 0, 0], rotation: [1, 0, 0, 0] }), RangeError);
assert.deepEqual([far.segments(), far.getPoint1Abs()], [kept, [1, 2, 3]]);
const wide = pointPoint.createRotSpring(1e308, 8);
assert.throws(() => wide.update(1e300), RangeError);
assert.deepEqual(wide.segments(), [[[0, 0, 0], [0, 0, 0]]]);
assert.throws(() => pointPoint.createSpring().setGeometryUpdatesDisabled("no"), RangeError);
