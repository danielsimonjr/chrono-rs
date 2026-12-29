// Replay utils-body-geometry.csv and utils-creators.csv (utils::ChBodyGeometry, utils::ChTSDAGeometry and
// the creators of ChUtilsCreators.h) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createBodyShapes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const local = name => readFile(new URL(name, import.meta.url), "utf8");
const obj = await local("utils-body-shapes.obj");
const file = "utils-body-shapes.obj";
const rows = async name => (await local(name)).trim().split("\n").map(l => l.split(",").map(Number));
// Largest error 4.11e-15 relative to max(1, |C++|).
const TOLERANCE = 2e-14;
let worst = 0;

function compare(actual, expected, what) {
    assert.equal(actual.length, expected.length, `${what}: rows`);
    actual.forEach((a, k) => {
        const e = expected[k];
        assert.equal(a.length, e.length, `${what} row ${k}`);
        a.forEach((x, i) => {
            const error = Math.abs(x - e[i]) / Math.max(1, Math.abs(e[i]));
            assert.ok(error <= TOLERANCE, `${what} row ${k} value ${i}: ${x} ${e[i]}`);
            worst = Math.max(worst, error);
        });
    });
}

const name = text => [text.length, ...new TextEncoder().encode(text)];
const frame = f => [...f.position, ...f.rotation];
const corners = m => [m.indices.length / 3, ...Array.from(m.indices).flatMap(i => Array.from(m.positions.slice(3 * i, 3 * i + 3)))];
const VISUAL = ["sphere", "box", "cylinder", "cone", "ellipsoid", "capsule", "roundedBox", "roundedCylinder", "mesh", "line",
    "segment", "spring"];
const COLLISION = ["sphere", "ellipsoid", "box", "roundedBox", "cylinder", "roundedCylinder", "capsule", "convexHull",
    "triangleMesh", "barrel", "point", "segment", "triangle", "connectedTriangle", "cone"];
const sizes = s => [s.points ? [s.points.length, ...s.points.flat()] : [], s.semiaxes ?? [], s.lengths ?? [], s.radius ?? [],
    s.mesh ? corners(s.mesh) : [], s.height ?? [], s.sphereRadius ?? [], s.line ?? [], s.resolution ?? [], s.turns ?? []].flat();
const visualRows = (index, body, shapes) => shapes.map(s => [4, index, body, 1, VISUAL.indexOf(s.type), Number(s.isMutable),
    ...frame(s.frame), Number(s.material !== null), ...(s.material?.color ?? [-1, -1, -1]), s.material?.opacity ?? 1,
    Number(s.wireframe), ...name(s.name), ...sizes(s)]);
const bodyRows = (index, bodies) => bodies.flatMap((b, k) => [
    [3, index, k, ...name(b.name), ...frame(b.frame), b.mass, ...b.inertia, Number(b.isFixed), Number(b.isCollisionEnabled), b.family,
        b.envelope, b.collisionShapes.length, b.visualShapes.length],
    ...b.collisionShapes.map(s => {
        const m = s.material;
        return [4, index, k, 0, COLLISION.indexOf(s.type), Number(s.isMutable), ...frame(s.frame), Number(m.contactMethod === "smc"),
            m.staticFriction, m.slidingFriction, m.restitution, m.young ?? 0, m.poisson ?? 0, m.kn ?? 0, m.gn ?? 0, m.kt ?? 0, m.gt ?? 0,
            ...sizes(s)];
    }),
    ...visualRows(index, k, b.visualShapes)]);
const empty = { name: "", frame: { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, mass: 1, inertia: [1, 0, 0, 0, 1, 0, 0, 0, 1],
    isFixed: false, isCollisionEnabled: false, family: 0, envelope: Math.fround(0.03), collisionShapes: [], visualShapes: [] };
const LISTS = { materials: "material", collBoxes: "box", collSpheres: "sphere", collCylinders: "cylinder", collCones: "cylinder",
    collMeshes: "mesh", collHulls: "hulls", visBoxes: "box", visSpheres: "sphere", visCylinders: "cylinder", visCones: "cylinder",
    visMeshes: "mesh", visLines: "line" };
const COLORS = ["colorBoxes", "colorSpheres", "colorCylinders", "colorCones", "colorMeshes"];

// The values of a row in order.
function reader(row, at) {
    const n = () => row[at++], list = k => row.slice(at, at += k), flag = () => n() === 1;
    const place = () => ({ position: list(3), rotation: list(4) });
    const color = () => { const c = list(3); return c[0] < 0 ? null : c; };
    const points = () => Array.from({ length: n() }, () => list(3));
    const read = {
        material: () => ({ mu: n(), cr: n(), young: n(), poisson: n(), kn: n(), gn: n(), kt: n(), gt: n() }),
        box: () => ({ ...place(), dimensions: list(3), material: n(), color: color() }),
        sphere: () => ({ position: list(3), radius: n(), material: n(), color: color() }),
        cylinder: () => ({ ...place(), radius: n(), length: n(), material: n(), color: color() }),
        mesh() {
            const r = { ...place(), interiorPoint: list(3), scale: n(), radius: n(), material: n(), color: color(), isMutable: flag() };
            const [vertices, faces] = list(2);
            return { ...r, mesh: { positions: list(3 * vertices), indices: list(3 * faces) } };
        },
        hulls: () => ({ material: n(), isMutable: flag(), hulls: Array.from({ length: n() }, points) }),
        line: () => ({ ...place(), points: points() }),
    };
    const geometry = () => {
        const g = { visModelFile: flag() ? { name: file, obj } : null };
        for (const key of COLORS) g[key] = list(3);
        for (const [key, kind] of Object.entries(LISTS)) g[key] = Array.from({ length: n() }, read[kind]);
        return g;
    };
    return { n, list, flag, place, geometry, done: () => assert.equal(at, row.length) };
}
const numbers = value => typeof value === "number" ? [value] : typeof value === "boolean" ? [Number(value)]
    : value === null ? [-1, -1, -1] : ArrayBuffer.isView(value) || Array.isArray(value) ? Array.from(value).flatMap(numbers)
        : Object.values(value).flatMap(numbers);
const geometryRow = ({ visModelFile, ...g }) => [COLORS, Object.keys(LISTS)].flat().flatMap(key => [g[key].length, ...numbers(g[key])]);

const shapes = await createBodyShapes(module);
const TYPES = ["none", "primitives", "mesh", "collision"], METHODS = ["nsc", "smc"];
{
    const list = await rows("utils-body-geometry.csv");
    const counts = Array(6).fill(0);
    let parts = [];
    for (let i = 0; i < list.length;) {
        const row = list[i++], index = row[1], results = [];
        while (i < list.length && [2, 3, 4].includes(list[i][0]) && list[i][1] === index) results.push(list[i++]);
        const r = reader(row, 2);
        if (row[0] === 5) {
            const color = r.list(3), visSegment = r.flag(), spring = r.flag();
            const visSpring = { radius: r.n(), resolution: r.n(), turns: r.n() };
            const made = shapes.createTSDAVisualizationAssets({ color, visSegment, visSpring: spring ? visSpring : null });
            compare(visualRows(index, 0, made), results, `TSDA ${index}`);
            counts[5]++;
            continue;
        }
        const [mode, a, b, quirks] = r.list(4), place = r.place(), geometry = r.geometry();
        const compiledQuirks = quirks === 1;
        r.done();
        counts[mode]++;
        shapes.reset();
        if (mode === 0) {
            shapes.createVisualizationAssets(geometry, { frame: place, type: TYPES[a], createMaterials: b === 1, compiledQuirks });
            compare(bodyRows(index, shapes.bodies()), results, `case ${index}`);
        } else if (mode === 1) {
            shapes.createCollisionShapes(geometry, { frame: place, family: a, contactMethod: METHODS[b] });
            compare(bodyRows(index, shapes.bodies()), results, `case ${index}`);
        } else if (mode === 2) {
            const { min, max } = shapes.calculateAABB(geometry, { compiledQuirks });
            const has = [shapes.hasCollision(geometry), shapes.hasVisualizationPrimitives(geometry, { compiledQuirks }),
                shapes.hasVisualizationMesh(geometry)];
            compare([[2, index, ...min, ...max, ...has.map(Number)]], results, `case ${index}`);
        } else if (mode === 3) parts.push({ frame: place, geometry });
        else {
            compare([geometryRow(shapes.combine(parts, { compiledQuirks }))], [geometryRow(geometry)], `case ${index}`);
            parts = [];
        }
    }
    assert.deepEqual(counts, [15, 4, 5, 6, 2, 4]);
}
{
    const material = { mu: Math.fround(0.45), cr: Math.fround(0.2), young: 3e6, poisson: 0.25, kn: 1e5, gn: 30, kt: 5e4, gt: 10 };
    const list = await rows("utils-creators.csv");
    let cases = 0;
    for (let i = 0; i < list.length;) {
        const row = list[i++], index = row[1], results = [];
        const operation = row[2];
        if (list[i][0] === 6) {
            const { hulls } = shapes.loadConvexHulls(obj);
            assert.deepEqual([6, hulls.length, ...hulls.flatMap(h => [h.length, ...h.flat()])], list[i++]);
        }
        while (i < list.length && list[i][0] !== 1) results.push(list[i++]);
        const r = reader(row, 3);
        const compiledQuirks = r.flag(), contactMethod = METHODS[r.n()], shown = r.flag(), color = r.list(3), place = r.place();
        const visual = shown || [15, 16, 18, 19].includes(operation) ? { color } : false;
        const o = { material, contactMethod, visual, frame: place, compiledQuirks };
        const text = { name: "part", obj };
        const { n, list: values, flag } = r;
        shapes.reset();
        [null,
            () => shapes.addSphereGeometry({ ...o, radius: n() }),
            () => shapes.addEllipsoidGeometry({ ...o, axes: values(3) }),
            () => shapes.addBoxGeometry({ ...o, size: values(3) }),
            () => shapes.addBiSphereGeometry({ ...o, radius: n(), centerDistance: n() }),
            () => shapes.addCapsuleGeometry({ ...o, radius: n(), height: n() }),
            () => shapes.addCylinderGeometry({ ...o, radius: n(), height: n() }),
            () => shapes.addCylinderGeometry({ ...o, radius: n(), p1: values(3), p2: values(3) }),
            () => shapes.addConeGeometry({ ...o, radius: n(), height: n() }),
            () => shapes.addRoundedBoxGeometry({ ...o, size: values(3), sphereRadius: n() }),
            () => shapes.addRoundedCylinderGeometry({ ...o, radius: n(), height: n(), sphereRadius: n() }),
            () => shapes.addTorusGeometry({ ...o, radius: n(), thickness: n(), segments: n(), angle: n() }),
            () => shapes.addTriangleGeometry({ ...o, vertices: [values(3), values(3), values(3)], name: "part" }),
            () => shapes.addTriangleMeshGeometry({ ...o, ...text }),
            () => shapes.addBoxContainer({ ...o, size: values(3), thickness: n(), faces: values(3) }),
            () => shapes.addTriangleMeshConvexDecomposition({ ...o, ...text, useOriginalAsset: flag() }),
            () => shapes.addTriangleMeshConvexDecompositionV2({ ...o, ...text, useOriginalAsset: flag() }),
            () => shapes.addTriangleMeshConvexDecompositionSplit({ ...o, ...text, totalMass: n() }),
            () => shapes.addConvexCollisionModel({ ...o, obj, name: file, useOriginalAsset: flag(), loadFrame: r.place(), parameters: {
                maxHulls: n(), maxMergedHulls: n(), maxHullVertices: n(), concavity: n(), smallClusterPercent: n(), fuseTolerance: n() } }),
            () => shapes.addConvexCollisionModel({ ...o, obj, name: file, decompose: false }),
            () => shapes.createBoxContainer({ ...o, size: values(3), thickness: n(), collide: flag(), overlap: flag(), closed: flag(),
                wireframe: flag() }),
            () => shapes.createCylindricalContainerFromBoxes({ ...o, radius: n(), height: n(), thickness: n(), numBoxes: n(),
                collide: flag(), overlap: flag(), closed: flag(), isBoxBase: flag(), partialVisualization: flag(), bottom: flag() }),
            () => shapes.addVisualizationCylinder({ radius: n(), p1: values(3), p2: values(3), visual }),
            () => {
                const fine = flag(), lines = (type, base) => Array.from({ length: n() },
                    () => `${type} ${values(3).map(x => x + base).join(" ")}\n`).join("");
                const arch = { ...o, visual: { color }, name: "part", obj: lines("v", 0) + lines("f", 1), useOriginalAsset: false };
                return fine ? shapes.addTriangleMeshConvexDecompositionV2(arch) : shapes.addTriangleMeshConvexDecomposition(arch);
            },
        ][operation]();
        r.done();
        compare(bodyRows(index, shapes.bodies()), results, `creator case ${index}`);
        cases++;
    }
    assert.equal(cases, 80);
}

// The documented results, the default.
const near = (a, b) => a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) < 1e-12, `${a} ${b}`));
shapes.reset();
const quarter = { position: [1, 0, 0], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] };
shapes.addBiSphereGeometry({ radius: 0.3, centerDistance: 2, frame: quarter });
near(shapes.body().visualShapes[0].frame.position, [0, 0, 0]);
assert.deepEqual(shapes.body().visualShapes[0].material, { color: [1, 1, 1], opacity: 1 });
shapes.reset();
shapes.addTorusGeometry({ radius: 1, thickness: 0.1, segments: 7, angle: 100 });
assert.equal(shapes.body().collisionShapes.length, 7);
near(shapes.body().collisionShapes[0].frame.rotation, [1, 0, 0, 0]);
shapes.addTriangleMeshConvexDecompositionSplit({ obj, totalMass: 6 });
assert.ok(Math.abs(shapes.bodies().reduce((m, b) => m + b.mass, 0) - 6) < 1e-12);
assert.ok(shapes.numBodies() > 1);
assert.equal(shapes.numBodies(), shapes.bodies().length);
const { mesh, hulls } = shapes.loadConvexMesh(obj);
assert.equal(mesh.indices.length, 3 * 36);
assert.ok(hulls.length >= 3 && hulls.every(h => h.length >= 4));

// Records by axis and by Wavefront text, and the type names.
const geometry = { materials: [{}], collCones: [{ axis: [1, 0, 0], radius: 0.5, length: 2, material: 0 }],
    collCylinders: [{ axis: [0, 1, 0], radius: 0.5, length: 2, material: 0 }], collMeshes: [{ obj, material: 0, scale: 2 }],
    collHulls: [{ obj, material: 0 }], visLines: [{ points: [[0, 0, 0], [1, 0, 0]] }] };
const merged = shapes.combine([{ geometry }, { frame: quarter, geometry }]);
near(merged.collCones[0].rotation, [Math.SQRT1_2, 0, Math.SQRT1_2, 0]);
assert.deepEqual([merged.collHulls.length, merged.visLines.length, merged.collHulls[1].material], [2, 2, 1]);
assert.equal(Math.max(...merged.collMeshes[0].mesh.positions), 8);
assert.ok(shapes.hasCollision(geometry) && !shapes.hasVisualizationMesh(geometry));
assert.deepEqual(TYPES.map(shapes.getVisualizationTypeAsString), ["NONE", "PRIMITIVES", "MESH", "COLLISION"]);

// Rejected input changes nothing.
const before = shapes.bodies();
for (const bad of [
    () => shapes.addSphereGeometry({ radius: -1 }), () => shapes.addSphereGeometry({ radius: 1, visual: { color: [2, 0, 0] } }),
    () => shapes.addSphereGeometry({ radius: 1, frame: { rotation: [1, 1, 0, 0] } }), () => shapes.addSphereGeometry({ radius: NaN }),
    () => shapes.addSphereGeometry({ radius: 1, size: 2 }), () => shapes.addSphereGeometry({ radius: 1, contactMethod: "x" }),
    () => shapes.addTorusGeometry({ radius: 1, thickness: 0.1, segments: 20, angle: 10, compiledQuirks: true }),
    () => shapes.addTorusGeometry({ radius: 1, thickness: 0.1, segments: 0 }),
    () => shapes.addBoxContainer({ size: [1, 1, 1], thickness: 0.1, faces: [3, 0, 0] }),
    () => shapes.addTriangleMeshGeometry({ obj: "v 0 0 0\n" }), () => shapes.addTriangleMeshGeometry({ obj, name: "a\0b" }),
    () => shapes.createCylindricalContainerFromBoxes({ radius: 1, height: 1, thickness: 0.1, numBoxes: 2 }),
    () => shapes.createCollisionShapes({ collSpheres: [{ radius: 1, material: 0 }] }),
    () => shapes.createCollisionShapes(geometry, { family: 15 }), () => shapes.createVisualizationAssets(geometry, { type: "x" }),
    () => shapes.createVisualizationAssets({ visModelFile: { name: "a.obj", obj: "" } }, { type: "mesh" }),
    () => shapes.combine([{ geometry: { collSpheres: [{ radius: 1, material: 3 }] } }]),
    () => shapes.combine([{ geometry: { unknown: [] } }]), () => shapes.loadConvexHulls("f 1 2 3\n"),
    () => shapes.loadConvexMesh(obj, { parameters: { maxHulls: 0 } }), () => shapes.body(99),
]) assert.throws(bad, RangeError, String(bad));
assert.deepEqual(shapes.bodies(), before);

// The largest list of shapes and the first above it, in the memory of the instance that holds them.
const { exports: wasm } = await WebAssembly.instantiate(module, {});
const numbersIn = values => {
    const offset = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, values.length).set(values);
};
const ring = n => {
    const values = [0, 0.8, 0.01, 2e7, 0.3, 2e5, 40, 2e5, 20, 1, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0.1, n, 1, 1, 0, 1, 0, 1];
    numbersIn(values);
    return Boolean(wasm.body_shapes_add(21, false));
};
assert.equal(ring(8191), true);
assert.ok(wasm.body_shapes_state(0) > 0);
assert.equal(ring(8192), false);
assert.equal(wasm.body_shapes_count(), 1);
const memory = [wasm.memory.buffer.byteLength];
// The largest text, of points, of faces and one byte more, in instances of their own.
for (const [line, extra, operation] of [["v 0 0 1\n", 0, 13], ["f 1 2 3\n", 0, 13], ["f 1 2 3\n", 0, 15], ["f 1 2 3\n", 1, 13]]) {
    const { exports: w } = await WebAssembly.instantiate(module, {});
    const head = "\0v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    const text = new TextEncoder().encode((head + line.repeat((2 ** 22 - head.length) >> 3)).padEnd(2 ** 22 + extra, "\n"));
    const at = w.input_buffer(text.length) >>> 0;
    new Uint8Array(w.memory.buffer, at, text.length).set(text);
    const values = [0, 0.8, 0.01, 2e7, 0.3, 2e5, 40, 2e5, 20, 1, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 0, ...(operation === 15 ? [1] : [])];
    const offset = w.mesh_values(values.length) >>> 0;
    new Float64Array(w.memory.buffer, offset, values.length).set(values);
    assert.equal(Boolean(w.body_shapes_add(operation, false)), false);
    assert.equal(w.body_shapes_count(), 0);
    memory.push(w.memory.buffer.byteLength);
}
// 2^20 numbers and one more.
const large = await createBodyShapes(module);
const cloud = Array.from({ length: 349509 }, (_, i) => [i, 1, 2]);
const hull = hulls => ({ materials: [{}], collHulls: [{ material: 0, hulls }] });
assert.equal(large.combine([{ geometry: hull([cloud]) }]).collHulls[0].hulls[0].length, cloud.length);
// A triangle without area (the chassis files of the HMMWV, Gator and U401 have some) keeps its points.
const flatFace = { materials: [{}], collHulls: [{ material: 0, obj: "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 2 0 0\nf 1 2 3\nf 1 2 4\n" }] };
assert.deepEqual(large.combine([{ geometry: flatFace }]).collHulls[0].hulls, [[[0, 0, 0], [1, 0, 0], [0, 1, 0], [2, 0, 0]]]);
assert.throws(() => large.combine([{ geometry: hull([cloud, []]) }]), RangeError);
memory.push(large.memoryBytes());
const bytes = Math.max(...memory);
assert.ok(bytes < 96 * 2 ** 20, `${memory}`);
console.log(`Wasm utils body shapes: 80 creators, 36 geometries, largest error ${worst.toExponential(3)}, ` +
    `largest memory ${(bytes / 2 ** 20).toFixed(1)} MiB`);

// #693. Sweep the transformed mesh in body units, before including the sphere.
const floor = radius => ({ collMeshes: [{
    position: [0.05, 0.03, 0.049], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
    scale: 0.5, radius, material: 0,
    mesh: { positions: [-0.5,-0.5,0.1, 0.5,-0.5,0.1, 0.5,0.5,0.1, -0.5,0.5,0.1], indices: [0,1,2, 0,2,3] },
}] });
assert.throws(() => shapes.calculateAABB(floor(-0.001)), RangeError);
for (const radius of [0, 0.001]) {
    const g = floor(radius);
    const raw = shapes.calculateAABB(g, { compiledQuirks: true });
    near(raw.min, [-0.2, -0.22, 0.099]);
    near(raw.max, [0.3, 0.28, 0.099]);
    const swept = shapes.calculateAABB(g);
    near(swept.min, raw.min.map(x => x - radius));
    near(swept.max, raw.max.map(x => x + radius));
    assert.equal(swept.max[2] >= 0.0995, radius > 0);
    g.collSpheres = [{ position: [1, 0, 0.099], radius: 0.01, material: 0 }];
    const mixed = shapes.calculateAABB(g);
    assert.equal(mixed.max[0], 1.01);
    assert.equal(mixed.min[0], swept.min[0]);
}
