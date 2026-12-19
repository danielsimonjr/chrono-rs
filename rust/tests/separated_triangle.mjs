// Single-precision contact witnesses for triangle and primitive cores.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const world = await createSystem(module);
const triangle = [[0, 0, 0], [2, 0, 0], [0, 2, 0]];
const box = [0.25, 0.125, 0.1875], cylinder = [0.1875, 0.1875, 0.25];
const near = (x, y) => assert.ok(Math.abs(x - y) < 1e-5, x + " != " + y);
const gap = 1 / 64;
function scene(half) {
    return { triangle, half, primitiveFrame: { position: [0.5, 0.5, half[2] + gap] }, meshMargin: 2 * gap };
}

// The scalar C++ mesh refresh traces, flat trials 85 and 245. The dispatch
// order affects the simplex. Swapping the two output points is insufficient.
for (const [half, meshFirst, pointA, pointB, normalOnB, distance] of [
    [box, true,
        [0.60000002384185791, 0.55555558204650879, 0.03125],
        [0.60000002384185791, 0.55555558204650879, 0.015625],
        [2 ** -19, -(2 ** -19), -1], -gap],
    [box, false,
        [0.60000002384185791, 0.55555552244186401, 0.015625],
        [0.60000008344650269, 0.55555546283721924, 0.03125],
        [2 ** -18, -(2 ** -18), 1], -gap],
    [cylinder, true,
        [0.55160897970199585, 0.54081112146377563, 0.03125],
        [0.55160892009735107, 0.54081124067306519, 0.015625],
        [-(2 ** -18), 2 ** -17, -1], -gap],
    [cylinder, false,
        [0.55051523447036743, 0.54963374137878418, 0.015625007450580597],
        [0.55051517486572266, 0.54963380098342896, 0.03125],
        [-5.7220431699533947e-06, 3.8146954466355965e-06, 1], -0.015624992549419403],
]) {
    const options = { ...scene(half), cylinder: half === cylinder, meshFirst };
    const hit = world.separatedTriangleContact(options);
    assert.deepEqual(hit, { pointA, pointB, normalOnB, distance });
    assert.deepEqual(world.scalarTriangleContact(options), hit);
    const [a, b] = meshFirst ? [{}, options.primitiveFrame] : [options.primitiveFrame, {}];
    const point = world.manifoldPointFromWorld(hit.pointA, hit.pointB, hit.normalOnB, a, b);
    const refreshed = world.refreshManifoldPoint(point, a, b, 0, options.meshMargin);
    assert.equal(refreshed.distance, -gap);
    assert.equal(refreshed.reported, true);
}

// Oblique penetrating cores from C++ mesh refresh trials 1921 and 2081.
// Changing the dispatch order also changes which witness survives refresh
// at zero threshold, even though both signed distances are negative.
for (const [half, meshFirst, pointA, pointB, normalOnB, distance, refreshedDistance, transverseSquared] of [
    [box, true,
        [0.6513392329216003, 0.4777163863182068, 0],
        [0.6513392329216003, 0.4777163863182068, -0.03906252980232239],
        [0, 0, -1], -0.03906252980232239, -0.03906252980232239, 2 ** -50],
    [box, false,
        [0.6513392329216003, 0.4777164161205292, -0.03906252980232239],
        [0.6513392329216003, 0.4777164161205292, -(2 ** -25)],
        [0, 0, 1], -0.0390625, -0.0390625, 0],
    [cylinder, true,
        [0.5366976857185364, 0.4851447641849518, 0],
        [0.5366976857185364, 0.48514479398727417, -0.03906182944774628],
        [0, 7.629525384800218e-7, -1], -0.03906182944774628, -0.03906181454658508, 0],
    [cylinder, false,
        [0.5366921424865723, 0.4851313829421997, -0.03906187415122986],
        [0.5366920828819275, 0.4851313829421997, -(2 ** -25)],
        [-7.629522542629275e-7, -3.8147612713146373e-7, 1], -0.03906184434890747, -0.03906184434890747, 2 ** -48],
]) {
    const primitiveFrame = {
        position: [0.5, 0.5, half === box ? 0.2607393060535722 : 0.2709196986639234],
        orientation: [0.961845118048074, 0.12189438920792808, 0.22440840626909309, 0.09816615487263644],
    };
    const options = { triangle, half, cylinder: half === cylinder, meshFirst, primitiveFrame };
    assert.equal(world.separatedTriangleContact(options), null);
    const hit = world.scalarTriangleContact(options);
    assert.deepEqual(hit, { pointA, pointB, normalOnB, distance });
    const [a, b] = meshFirst ? [{}, primitiveFrame] : [primitiveFrame, {}];
    const point = world.manifoldPointFromWorld(hit.pointA, hit.pointB, hit.normalOnB, a, b);
    const refreshed = world.refreshManifoldPoint(point, a, b, 0, 0);
    assert.equal(refreshed.distance, refreshedDistance);
    assert.equal(refreshed.transverseSquared, transverseSquared);
    assert.equal(refreshed.retained, transverseSquared === 0);
    assert.equal(refreshed.reported, transverseSquared === 0);
}

{
    const implicit = world.separatedTriangleContact(scene(box));
    assert.deepEqual(implicit, world.separatedTriangleContact({
        ...scene(box), cylinder: false, meshFirst: true, meshFrame: {}, primitiveMargin: 0, threshold: 0,
    }));
    implicit.pointA.fill(0);
    assert.equal(world.separatedTriangleContact(scene(box)).pointA[2], 2 * gap);
    // A penetrating core requires a different contact query.
    for (const half of [box, cylinder]) {
        assert.equal(world.separatedTriangleContact({ ...scene(half), cylinder: half === cylinder,
            primitiveFrame: { position: [0.5, 0.5, half[2] - 2 * gap] }, threshold: 4 * gap }), null);
    }
}

// Both frames cycle XYZ to YZX, placing the triangle on the world plane X=3.
// In the positive gap the primitive's own margin and threshold act independently.
for (const half of [box, cylinder]) {
    const sim = await createShaftCoupledSystem(module);
    const w = sim.world;
    const q = [0.5, 0.5, 0.5, 0.5];
    const id = w.addBody({ position: [3 + half[2] + gap, -1.5, 1.5] });
    w.setOrientation(id, q);
    const saved = sim.checkpoint();
    const options = {
        triangle: triangle.map(v => new Float32Array(v)), half: new Float64Array(half), cylinder: half === cylinder,
        meshFrame: { position: [3, -2, 1], rotation: q }, primitiveFrame: w.state(id), primitiveMargin: gap / 2,
    };
    assert.equal(w.separatedTriangleContact(options), null);
    assert.equal(w.scalarTriangleContact(options), null);
    const hit = w.separatedTriangleContact({ ...options, threshold: gap * 2 });
    assert.deepEqual(w.scalarTriangleContact({ ...options, threshold: gap * 2 }), hit);
    near(hit.distance, gap / 2);
    near(hit.pointA[0], 3);
    near(hit.pointB[0], 3 + gap / 2);
    near(hit.normalOnB[0], -1);
    assert.deepEqual(saved, sim.checkpoint());
}

for (const query of [world.separatedTriangleContact, world.scalarTriangleContact]) {
    const valid = scene(box);
    for (const bad of [null, undefined, "box", [], {}, { ...valid, extra: true }]) {
        assert.throws(() => query(bad), RangeError);
    }
    for (const bad of [
        { triangle: null }, { triangle: triangle.slice(1) }, { triangle: [triangle[0], triangle[1], [0, 1, NaN]] },
        { triangle: [triangle[0], triangle[1], [1, 0, 0]] },
        { meshFrame: null }, { primitiveFrame: { rotation: [1, 0, 1, 0] } }, { meshFrame: { orientation: [0, 0, 0, 0] } },
        { meshFirst: 1 }, { cylinder: null }, { cylinder: true }, { half: [-1, 1, 1] }, { half: [1, 0, 1] },
        { half: [1, 2] }, { half: [1, 2, "3"] }, { half: [1, 1, Infinity] },
    ]) {
        assert.throws(() => query({ ...valid, ...bad }), RangeError);
    }
    for (const field of ["meshMargin", "primitiveMargin", "threshold"]) {
        for (const value of [-1, null, NaN, Infinity, false, "1", 1e30]) {
            assert.throws(() => query({ ...valid, [field]: value }), RangeError);
        }
    }
    // Each square is finite in f32 individually. The combined range is not.
    assert.throws(() => query({
        ...valid, meshMargin: 1e19, primitiveMargin: 1e19,
    }), RangeError);
}

// The raw ABI distinguishes invalid inputs (-1) from a valid miss (0).
const { exports: wasm } = await WebAssembly.instantiate(module);
for (const call of [wasm.separated_triangle_contact, wasm.scalar_triangle_contact]) {
    const query = (cylinder, first) => call(...box, cylinder, first, 0, 0, 0);
    const pose = [0, 0, 0, 1, 0, 0, 0];
    const values = [...triangle.flat(), ...pose, 0, 0, 10, 1, 0, 0, 0];
    const start = wasm.mesh_values(values.length) >>> 0;
    new Float64Array(wasm.memory.buffer, start, values.length).set(values);
    assert.equal(query(2, 1), -1);
    assert.equal(query(0, -1), -1);
    assert.equal(query(0, 1), 0);
    wasm.mesh_values(values.length - 1);
    assert.equal(query(0, 1), -1);
}
