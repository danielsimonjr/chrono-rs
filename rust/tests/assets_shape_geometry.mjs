// The primitive visual shapes built from their geometry objects and GetGeometry through Wasm,
// against src/tests/rust/assets-shape-geometry.sh: bounding box and sizes, exact.
// node rust/tests/assets_shape_geometry.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualShape } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("assets-shape-geometry.txt", import.meta.url), "utf8");
const row = name => table.split("\n").find(l => l.split(" ")[0] === name).split(" ").slice(1).map(Number);
const shapes = await createVisualShape(module);
const cases = [
    ["box", { type: "box", lengths: [1.5, 0.25, 3] }],
    ["sphere", { type: "sphere", radius: 0.7 }],
    ["ellipsoid", { type: "ellipsoid", axes: [1, 2.5, 0.5] }],
    ["cylinder", { type: "cylinder", radius: 0.4, height: 1.9 }],
    ["capsule", { type: "capsule", radius: 0.3, height: 1.1 }],
    ["cone", { type: "cone", radius: 0.6, height: 1.3 }],
    ["roundedbox", { type: "roundedBox", lengths: [2, 1, 0.5], sphereRadius: 0.1 }],
    ["roundedcylinder", { type: "roundedCylinder", radius: 0.8, height: 2.2, sphereRadius: 0.15 }],
];
const flat = g => Object.entries(g).filter(([k]) => k !== "type").flatMap(([, v]) => v);
const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
for (const [name, geometry] of cases) {
    const shape = shapes.fromGeometry(geometry);
    const { min, max } = shape.getBoundingBox();
    const g = shape.getGeometry();
    assert.equal(g.type, geometry.type);
    // Ellipsoid geometry reports its axes; the C++ table holds GetSemiaxes.
    const sizes = name === "ellipsoid" ? g.axes.map(a => a / 2) : flat(g);
    assert.ok(same([...min, ...max, ...sizes], row(name)), name);
    // The default geometry: zero sizes and the box of zeros.
    const zero = shapes.fromGeometry({ type: geometry.type });
    const z = zero.getBoundingBox(), zg = zero.getGeometry();
    assert.ok(same([...z.min, ...z.max, ...flat(zg)].map(Math.abs), row(`default-${name}`).map(Math.abs)), name);
}
assert.equal(shapes.fromGeometry(cases[0][1]).getHalflengths()[2], 1.5);
// Rejections.
assert.throws(() => shapes.fromGeometry({ type: "barrel" }), RangeError);
assert.throws(() => shapes.fromGeometry({ type: "sphere", radius: -1 }), RangeError);
assert.throws(() => shapes.fromGeometry({ type: "cylinder", radius: 1 }), RangeError);
assert.throws(() => shapes.fromGeometry({ type: "box", lengths: [1, NaN, 1] }), RangeError);
assert.equal(shapes.box(1, 2, 3).getGeometry, undefined);
console.log(`assets_shape_geometry: ${cases.length} shapes and their defaults; exact`);
