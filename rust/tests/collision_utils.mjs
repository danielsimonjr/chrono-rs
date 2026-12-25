// The functions of ChCollisionUtils.h and the shapes of ChConvexShape.h, on
// the table of collision_utils.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { collideConvex, convexSupport, createCollisionUtils, gridLeaves } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("collision-utils.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const rows = kind => table.filter(r => r[0] === kind);

const tol = 1e-12;
let worst = 0;
const near = (a, b) => {
    assert.equal(a.length, b.length);
    a.forEach((x, i) => { worst = Math.max(worst, Math.abs(x - b[i])); });
    assert.ok(worst <= tol, `${a} ${b}`);
};
const utils = await createCollisionUtils(module);
const compiled = await createCollisionUtils(module, {compiledQuirks: true});

const custom = r => {
    const [type, x, y, z, sweep] = r.slice(1);
    return {
        0: {type: "sphere", radius: x}, 1: {type: "ellipsoid", semiAxes: [x, y, z]}, 2: {type: "box", half: [x, y, z]},
        3: {type: "roundedBox", half: [x, y, z], sweep}, 4: {type: "cylinder", radius: x, halfLength: z},
        5: {type: "roundedCylinder", radius: x, halfLength: z, sweep}, 6: {type: "capsule", radius: x, halfLength: y},
        14: {type: "cone", radius: x, halfHeight: z},
    }[type];
};
for (const r of rows(1)) {
    const position = r.slice(6, 9), rotation = r.slice(9, 13), envelope = r[13], n = r.slice(14, 17);
    const shape = custom(r);
    const s = await convexSupport(module, {...shape, position, rotation}, n, {envelope, compiledQuirks: true});
    near([...s.local, ...s.vertex, ...s.center], [...r.slice(17, 20), ...r.slice(23, 26), ...position]);
    near((await convexSupport(module, shape, n, {envelope, compiledQuirks: true})).vertex, r.slice(20, 23));
    if (shape.type === "capsule") {
        const d = await convexSupport(module, shape, n);
        near(d.local, [shape.radius * n[0], shape.radius * n[1], shape.radius * n[2] + shape.halfLength * Math.sign(n[2])]);
    }
}
for (const r of rows(2)) {
    const count = r[2], points = Array.from({length: count}, (_, k) => r.slice(3 + 3 * k, 6 + 3 * k));
    const t = r.slice(3 + 3 * count), position = t.slice(0, 3), rotation = t.slice(3, 7), n = t.slice(8, 11);
    const shape = {7: {type: "hull", points}, 12: {type: "triangle", vertices: points},
        15: {type: "tetrahedron", indices: [3, 1, 0, 2], nodes: [points[2], points[1], points[3], points[0]]}}[r[1]];
    const s = await convexSupport(module, {...shape, position, rotation}, n, {envelope: t[7]});
    const center = r[1] === 7 ? s.center.map((x, i) => x - position[i]) : s.center;
    near([...s.local, ...s.vertex, ...center], t.slice(11));
    // The position of a triangle and of a tetrahedron is zero, whatever the caller gives.
    if (r[1] !== 7) assert.deepEqual(await convexSupport(module, shape, n, {envelope: t[7]}), s);
}
for (const r of rows(3)) {
    const half = r.slice(2, 5);
    const shape = [{type: "plane", half}, {type: "disk", radius: half[0]}, {type: "rectangle", half}][r[1]];
    const n = r.slice(5, 8), s = utils.flatSupport(shape, n);
    near([...s.point, ...s.center], [...r[8] ? r.slice(9) : [half[0], 0, 0], 0, 0, 0]);
    if (r[8]) assert.deepEqual(compiled.flatSupport(shape, n), s);
    else assert.throws(() => compiled.flatSupport(shape, n), RangeError); // NaN in C++
}
for (const r of rows(4)) {
    const t = [r.slice(1, 4), r.slice(4, 7), r.slice(7, 10)], p = r.slice(10, 13);
    const c = compiled.snapToTriangle(t, p), d = utils.snapToTriangle(t, p);
    assert.equal(c.onEdge, r[13] === 1);
    near([...c.point, ...c.barycentric], r.slice(14));
    near([0, 1, 2].map(k => t.reduce((sum, x, i) => sum + d.barycentric[i] * x[k], 0)), r.slice(14, 17));
}
for (const r of rows(5)) {
    const nodes = Array.from({length: 5}, (_, k) => r.slice(4 + 3 * k, 7 + 3 * k));
    const c = compiled.findTriIndex(r.slice(1, 4), r.slice(19, 23), nodes);
    assert.equal(c.face, r[23]);
    near(c.barycentric, r.slice(24));
}
near(utils.findTriIndex([0.7, 0.2, -1], [0, 1, 2, 3], [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]).barycentric, [0.1, 0.7, 0.2]);
for (const r of rows(6)) near(utils.faceNormal(r.slice(1, 4), r[4]), r.slice(5));
for (const r of rows(7)) near(utils.closestCorner(r.slice(1, 4), r.slice(4, 7)), r.slice(7));
for (const r of rows(0)) assert.deepEqual(utils.hashDecode(r[1], r.slice(2, 5)), r.slice(5));

let scene;
for (let k = 0; k < 6; k++) {
    const of = kind => rows(8).filter(r => r[1] === k && r[2] === kind);
    scene = {
        grid: {bins: of(2)[0].slice(4, 7)}, bodies: of(1).map(() => ({active: true, collide: true})),
        shapes: of(0).map(r => ({body: r[4], family: r[5], mask: r[6], min: r.slice(7, 10), max: r.slice(10, 13)})),
    };
    const [density, bins, ...e] = of(3)[0].slice(3);
    const l = await gridLeaves(module, scene, density);
    assert.equal(l.leaves.length, bins);
    assert.deepEqual([...l.leaves, ...l.intersections, l.entries.length, ...l.entries.map(x => x[0]),
        ...l.entries.map(x => x[1])], e);
}
console.log(`collision_utils.mjs: largest difference ${worst}`);

// The node list with indices gives the contact of the four nodes.
const nodes = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ball = {type: "sphere", radius: 0.2, position: [0.2, 0.2, -0.1]};
const [plain, indexed] = await collideConvex(module, [{a: {type: "tetrahedron", nodes}, b: ball},
    {a: {type: "tetrahedron", nodes: [[9, 9, 9], ...nodes], indices: [1, 2, 3, 4]}, b: ball}]);
assert.ok(plain.depth < 0);
assert.deepEqual(indexed, plain);

// Rejected requests throw; a later request still works.
const up = [0, 0, 1];
for (const [shape, n, options] of [
    [{type: "sphere"}, up, {}], // ConvexBase and ConvexShapeCustom without arguments: radius zero
    [{type: "sphere", radius: 1}, up, {envelope: -1}],
    [{type: "sphere", radius: 1}, [0, 0, 0], {}],
    [{type: "sphere", radius: 1}, [0, NaN, 1], {}],
    [{type: "other"}, up, {}],
    [{type: "tetrahedron", nodes, indices: [0, 1, 2, 4]}, up, {}],
    [{type: "box", half: [1, 1, 1], rotation: [2, 0, 0, 0]}, up, {}],
    [{type: "tetrahedron", nodes, indices: [0, 1, 2, 9]}, up, {}],
    [{type: "tetrahedron", nodes, indices: [0, 1, 2]}, up, {}],
]) await assert.rejects(convexSupport(module, shape, n, options));
for (const f of [
    () => utils.hashDecode(3, [0, 1, 1]), () => utils.hashDecode(-1, [1, 1, 1]), () => utils.hashDecode(0.5, [1, 1, 1]),
    () => utils.faceNormal([1, 1, 1], 3), () => utils.faceNormal([NaN, 1, 1], 1),
    () => utils.closestCorner([-1, 1, 1], up), () => utils.flatSupport({type: "disk", radius: -1}, up),
    () => utils.flatSupport({type: "sphere", radius: 1}, up), () => utils.snapToTriangle(nodes.slice(0, 2), up),
    () => utils.snapToTriangle([[NaN, 0, 0], ...nodes.slice(0, 2)], up),
    // Vectors of a wrong length whose values add up to a valid record.
    () => utils.faceNormal([1, 1], [1, 1]), () => utils.closestCorner([1, 1], [1, 0, 0, 1]),
    () => utils.flatSupport({type: "plane", half: [1, 1]}, [1, 0, 0, 1]),
    () => utils.snapToTriangle([[0, 0], [0, 1, 0, 0], [0, 1, 0]], up),
    () => utils.findTriIndex(up, [0, 1, 2, 4], nodes), () => utils.findTriIndex(up, [0, 1, 2], nodes),
]) assert.throws(f, RangeError);
for (const density of [0, -1, NaN, 1e12]) await assert.rejects(gridLeaves(module, scene, density), RangeError);

// Raw exports: a rejection leaves the input in place, and the largest scene
// of leaves stays below 96 MiB.
const {exports: wasm} = await WebAssembly.instantiate(module);
const write = values => {
    const p = wasm.mesh_values(values.length);
    new Float64Array(wasm.memory.buffer, p, values.length).set(values);
};
const kept = (values, call) => {
    write(values);
    assert.equal(call(), -1);
    assert.deepEqual([...new Float64Array(wasm.memory.buffer, wasm.output_buffer(), values.length)], values);
};
kept([1, 2, 3], () => wasm.collision_utility(0, false));
kept([1, 2, 3, 4], () => wasm.collision_utility(8, false));
kept([0, 0, 0, 1, 0], () => wasm.collision_support(false));
kept([2, 0, 1, 1], () => wasm.collision_leaves(false));
// One bin with one wide box: 2^20 intersections are the most.
const wide = (n, m) => [1, 0, 1, 1, 1, 1, 1, 1, ...Array(n).fill([0, 1, 32767, 0, 0, 0, 1, 1, 1]).flat(),
    ...Array(m).fill([0, 1, 32767, 0.505, 0.505, 0.505, 0.505, 0.505, 0.505]).flat()];
const edge = 1 << 20;
const limit = wide(1, 0);
limit[0] = 101.5 ** 3;
write(limit);
assert.equal(wasm.collision_leaves(false), 1 + 2 + 2 * 101 ** 3);
limit[0] = 102.5 ** 3;
kept(limit, () => wasm.collision_leaves(false));
assert.ok(101 ** 3 <= edge && 102 ** 3 > edge);
for (let i = 0; i < 4; i++) {
    limit[0] = 101.5 ** 3;
    write(limit);
    assert.ok(wasm.collision_leaves(false) > 0);
}
// One shape over a grid of 1024 x 1023 bins, each with one leaf. The grid is
// 0.1 % larger than the shape on every side, so the outer bins stay empty.
write([.5, 0, 1024, 1023, 1, 1, 1, 1, 0, 1, 32767, 0, 0, 0, 1024, 1023, 1]);
assert.equal(wasm.collision_leaves(false), 1 + 4 * 1022 * 1021);
const bytes = wasm.memory.buffer.byteLength;
assert.ok(bytes < 96 << 20, `${bytes}`);
console.log(`collision_utils.mjs: ${(bytes / 2 ** 20).toFixed(1)} MiB at the largest leaf grid`);
