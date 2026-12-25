// GetBoundingBox, getters and GetTypeAsString of the primitive visual shapes
// through Wasm, against src/tests/rust/assets-shapes.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualShape } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const f = await createVisualShape(module);
const shapes = [
    [f.box(0.4, 1.5, 2.25), s => [...s.getLengths(), ...s.getHalflengths()]],
    [f.sphere(0.7), s => [s.getRadius()]],
    [f.ellipsoid(0.3, 1.25, 2), s => [...s.getSemiaxes(), ...s.getAxes()]],
    [f.cylinder(0.6, 1.8), s => [s.getRadius(), s.getHeight()]],
    [f.capsule(0.35, 1.1), s => [s.getRadius(), s.getHeight(), s.getLength()]],
    [f.cone(0.9, 2.6), s => [s.getRadius(), s.getHeight()]],
    [f.roundedBox(1.2, 0.8, 2.4, 0.15), s => [...s.getLengths(), ...s.getHalflengths(), s.getSphereRadius()]],
    [f.roundedCylinder(0.5, 1.4, 0.1), s => [s.getRadius(), s.getHeight(), s.getSphereRadius()]],
    [f.barrel(-0.4, 0.9, 0.7, 0.5, 0.2), s => [s.getHlow(), s.getHsup(), s.getRvert(), s.getRhor(), s.getRoffset()]],
    [f.barrel(-1.2, 1.3, 0.7, 0.5, 0.2), s => [s.getHlow(), s.getHsup(), s.getRvert(), s.getRhor(), s.getRoffset()]],
];
const csv = await readFile(new URL("assets-shapes.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(l => l.split(","));
// Sums and halvings of the inputs: exact up to one rounding.
const tol = 1e-15;
let worst = 0;
shapes.forEach(([shape, getters], i) => {
    const e = rows[i].map(Number);
    assert.equal(f.typeAsString(e[1]), shape.getTypeAsString());
    const { min, max } = shape.getBoundingBox();
    const a = [...min, ...max, ...getters(shape)];
    assert.equal(a.length, e.length - 2);
    a.forEach((x, k) => {
        assert.ok(Math.abs(x - e[k + 2]) <= tol, `${shape.getTypeAsString()}: ${a} vs ${e}`);
        worst = Math.max(worst, Math.abs(x - e[k + 2]));
    });
});
for (let t = 0; t <= 16; t++) {
    const [kind, type, ...codes] = rows[shapes.length + t];
    assert.deepEqual([kind, type, String.fromCharCode(...codes.map(Number))], ["1", String(t), f.typeAsString(t)]);
}
assert.deepEqual(rows[shapes.length + 17], ["2", "0", "0", "0"]);
const report = [f.reportUnsupported("SURFACE", "VSG"), f.reportUnsupported("SURFACE", "VSG"),
    f.reportUnsupported("SURFACE", "Irrlicht")].map(Number).map(String);
assert.deepEqual(rows[shapes.length + 18], ["3", ...report]);
// Rejections: sizes the geometry refuses, a missing getter, names and limits.
// A shape of zero sizes has a box of zeros, as in C++ (assets-shape-geometry.txt).
for (const zero of [f.box(0, 0, 0), f.sphere(0), f.cone(0, 0)]) {
    const { min, max } = zero.getBoundingBox();
    assert.ok([...min, ...max].every(x => x === 0));
}
assert.throws(() => f.sphere(-1), RangeError);
assert.throws(() => f.cylinder(-1, 1), RangeError);
assert.throws(() => f.box(1, NaN, 1), RangeError);
assert.equal(f.sphere(1).getLengths, undefined);
assert.throws(() => f.reportUnsupported("SURFACE", ""), RangeError);
assert.throws(() => f.reportUnsupported("SURFACE", "x".repeat(257)), RangeError);
assert.equal(f.reportUnsupported("SURFACE", "x".repeat(256)), true);
assert.throws(() => f.reportUnsupported("NOT_A_SHAPE", "VSG"), RangeError);
console.log(`assets_shapes: ${shapes.length} shapes, largest error ${worst}`);
