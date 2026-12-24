// Replay tests/collision-shapes.csv (the ChCollisionShape classes,
// src/tests/rust/collision-shapes.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCollisionShape } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
// Copies, halvings and sums of exactly representable inputs: exact.
const TOL = 0;
const rows = (await readFile(new URL("collision-shapes.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 46);
const halves = s => [...s.halfLengths, ...s.lengths];
const rh = s => [s.radius, s.height];
const p = s => s.parameters;
const mesh = {vertices: [[0, 0, 0], [1, 0, 0], [0, 2, 0.5], [1, 2, -0.5]], faces: [[0, 1, 2], [1, 3, 2]]};
const path = [{type: "segment", start: [0, 0, 0], end: [1, 0, 0]},
    {type: "arc", origin: [1, 0.5, 0], radius: 0.5, angle1: -Math.PI / 2, angle2: Math.PI / 2, counterclockwise: true}];
const cases = [
    [{type: "sphere", empty: true}, s => [s.radius]],
    [{type: "sphere", material: "nsc", radius: 0.3}, s => [s.radius]],
    [{type: "sphere", material: "smc", radius: 0.4}, s => [s.radius]],
    [{type: "ellipsoid", empty: true}, halves],
    [{type: "ellipsoid", material: "nsc", axes: [1, 2, 3]}, halves],
    [{type: "ellipsoid", material: "smc", axes: [0.5, 0.25, 4]}, halves],
    [{type: "ellipsoid", material: "nsc", axes: [0.1, 0.2, 0.3]}, halves],
    [{type: "box", empty: true}, halves],
    [{type: "box", material: "nsc", lengths: [1, 2, 3]}, halves],
    [{type: "box", material: "smc", lengths: [0.5, 0.25, 4]}, halves],
    [{type: "box", material: "nsc", lengths: [0.1, 0.2, 0.3]}, halves],
    [{type: "roundedBox", empty: true}, s => [...halves(s), s.sweepRadius]],
    [{type: "roundedBox", material: "nsc", lengths: [1, 2, 3], sphereRadius: 0.1}, s => [...halves(s), s.sweepRadius]],
    [{type: "roundedBox", material: "smc", lengths: [0.5, 0.25, 4], sphereRadius: 0.05}, s => [...halves(s), s.sweepRadius]],
    [{type: "roundedBox", material: "nsc", lengths: [0.1, 0.2, 0.3], sphereRadius: 0.01}, s => [...halves(s), s.sweepRadius]],
    [{type: "cylinder", empty: true}, rh],
    [{type: "cylinder", material: "nsc", radius: 0.5, height: 2}, rh],
    [{type: "cylinder", material: "smc", radius: 0.25, height: 3}, rh],
    [{type: "roundedCylinder", empty: true}, s => [...rh(s), s.sweepRadius]],
    [{type: "roundedCylinder", material: "nsc", radius: 0.5, height: 2, sphereRadius: 0.1}, s => [...rh(s), s.sweepRadius]],
    [{type: "roundedCylinder", material: "smc", radius: 0.25, height: 3, sphereRadius: 0.05}, s => [...rh(s), s.sweepRadius]],
    [{type: "capsule", empty: true}, s => [...rh(s), s.capsuleLength]],
    [{type: "capsule", material: "nsc", radius: 0.5, height: 2}, s => [...rh(s), s.capsuleLength]],
    [{type: "capsule", material: "smc", radius: 0.25, height: 3}, s => [...rh(s), s.capsuleLength]],
    [{type: "cone", empty: true}, rh],
    [{type: "cone", material: "nsc", radius: 0.5, height: 2}, rh],
    [{type: "cone", material: "smc", radius: 0.25, height: 3}, rh],
    [{type: "convexHull", empty: true}, s => [s.parameters.length / 3]],
    [{type: "convexHull", material: "nsc", points: [[1, 2, 3], [-1, 0.5, 2], [0, -4, 1], [0.25, 0, -2]]},
        s => [s.parameters.length / 3, ...s.parameters.slice(0, 3)]],
    [{type: "triangleMesh", material: "nsc", ...mesh, isStatic: true, isConvex: false, radius: 0.01}, s => [...p(s).slice(0, 3), p(s)[4]]],
    [{type: "triangleMesh", material: "smc", ...mesh, isStatic: false, isConvex: true}, s => [...p(s).slice(0, 3), p(s)[4]]],
    [{type: "barrel", material: "nsc", yLow: -0.2, yHigh: 0.3, axisVert: 0.8, axisHor: 1.2, rOffset: 0.1}, p],
    [{type: "barrel", material: "smc", yLow: -0.5, yHigh: 0.1, axisVert: 0.4, axisHor: 0.6, rOffset: 0.05}, p],
    [{type: "point", empty: true}, p],
    [{type: "point", material: "nsc", point: [1, -2, 0.5], radius: 0.05}, p],
    [{type: "segment", material: "smc", points: [[0.5, 1, -1], [2, -1, 3]], owns: [true, false], radius: 0.02}, p],
    [{type: "triangle", empty: true}, p],
    [{type: "triangle", material: "nsc", vertices: [[0, 0, 1], [2, -1, 0], [-1, 3, 2]]}, p],
    [{type: "triangle", material: "smc", vertices: [[1, 1, 1], [1, 2, 1], [3, 1, -1]]}, p],
    [{type: "connectedTriangle", material: "nsc", vertices: [[0, 0, 0], [1, 0, 0.5], [0, 2, -0.5]], neighbors: [null, [2, 2, 0], null],
        ownsVertex: [true, false, true], ownsEdge: [false, true, true], sphereRadius: 0.005},
        s => [...p(s).slice(21, 28), ...p(s).slice(9, 12)]],
    [{type: "path2D", material: "nsc", pieces: path}, s => [s.sweepRadius, (s.parameters.length - 1) / 10]],
    [{type: "path2D", material: "smc", pieces: path, sweepRadius: 0.02}, s => [s.sweepRadius, (s.parameters.length - 1) / 10]],
    [{type: "segment2D", material: "nsc", start: [0, 1, 0], end: [2, 1, 0], sweepRadius: 0.01}, s => [s.sweepRadius, ...p(s).slice(0, 6)]],
    [{type: "arc2D", material: "smc", origin: [1, 2, 0], radius: 0.75, angle1: 0.5, angle2: 2.5, counterclockwise: true, sweepRadius: 0.03},
        s => [s.sweepRadius, ...p(s).slice(3, 7), ...p(s).slice(0, 3)]],
    [{type: "tetrahedron", material: "nsc"}, () => []],
    [{type: "unknown", empty: true}, () => []],
];
assert.equal(cases.length, rows.length);
let worst = 0;
for (const [k, [options, getters]] of cases.entries()) {
    const shape = await createCollisionShape(module, options);
    const before = shape.state();
    shape.setMutable(true);
    shape.setParentShape(k === 0 ? null : k - 1);
    const s = shape.state();
    assert.equal(s.typeName.replace("ROUNDEDCYL", "ROUNDEDCYLINDER").replace("UNKNOWN_SHAPE", "UNKNOWN"), s.type.toUpperCase());
    const values = getters(s);
    while (values.length < 10) values.push(0);
    const actual = [k, ["sphere", "ellipsoid", "box", "roundedBox", "cylinder", "roundedCylinder", "capsule", "convexHull",
        "triangleMesh", "barrel", "point", "segment", "triangle", "connectedTriangle", "cone", "tetrahedron", "path2D",
        "segment2D", "arc2D", "unknown"].indexOf(s.type), Number(s.hasMaterial), [null, "nsc", "smc"].indexOf(s.contactMethod) - 1,
        Number(before.isMutable), Number(s.isMutable), Number(s.parentShape !== null), ...s.boundingBox.min, ...s.boundingBox.max,
        ...values];
    assert.equal(actual.length, rows[k].length);
    actual.forEach((a, j) => {
        const err = Math.abs(a - rows[k][j]);
        worst = Math.max(worst, err);
        assert.ok(err <= TOL, `row ${k} column ${j}: ${a} != ${rows[k][j]}`);
    });
}

// Rejections build nothing and keep the previous shape.
const shape = await createCollisionShape(module, {type: "sphere", radius: 0.5});
for (const bad of [{type: "sphere", radius: -1}, {type: "box", lengths: [1, NaN, 1]}, {type: "capsule", radius: 0.1, height: Infinity},
    {type: "segment", points: [[0, 0, 0], [1, 0, 0]], owns: [true, 2], radius: 0.1}, {type: "point", point: [0, 0, 0], radius: -0.1},
    {type: "triangleMesh", vertices: [[0, 0, 0]], faces: [[0, 0, 5]], isStatic: true, isConvex: false},
    {type: "sphere", material: "nsc", empty: true}, {type: "nope"}]) {
    await assert.rejects(createCollisionShape(module, bad));
}
assert.throws(() => shape.setParentShape(-2));

// Raw exports: a slot that a shape does not read must still be finite, and a repeated report stays 0 after 1024
// different ones.
{
    const wasm = (await WebAssembly.instantiate(module)).exports;
    const values = d => {
        const at = wasm.mesh_values(d.length) >>> 0;
        new Float64Array(wasm.memory.buffer, at, d.length).set(d);
    };
    const text = t => {
        const b = new TextEncoder().encode(t), at = wasm.input_buffer(b.length) >>> 0;
        new Uint8Array(wasm.memory.buffer, at, b.length).set(b);
    };
    // Connected triangle (type 13): vertices, neighbor flags, neighbors, owns flags, sphere radius.
    const triangle = [0, 0, 0, 1, 0, 0.5, 0, 2, -0.5, 0, 1, 0, 0, 0, 0, 2, 2, 0, 0, 0, 0, 1, 0, 1, 0, 1, 1, 0.005];
    values(triangle);
    assert.equal(wasm.collision_shape_new(13, 0, 0), 1);
    triangle[12] = NaN;
    values(triangle);
    assert.equal(wasm.collision_shape_new(13, 0, 0), 0);
    for (let i = 0; i < 1024; i++) {
        text(`backend ${i}`);
        assert.ok(wasm.collision_shape_report_unsupported(1) > 0);
    }
    text("backend 7");
    assert.equal(wasm.collision_shape_report_unsupported(1), 0);
    text("backend 1024");
    assert.equal(wasm.collision_shape_report_unsupported(1), -1);
}
console.log(`collision-shapes: ${rows.length} shapes, largest error ${worst}`);
