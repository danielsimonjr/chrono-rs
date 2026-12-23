// CRGTerrain (CRGTerrain.h) through Wasm: the closed forms of terrain_crg.rs
// on the same roads (OpenCRG is not in the tree, so there is no compiled
// reference), the rejections and the input and mesh limits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCrgTerrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const road = name => readFile(new URL(`../../data/vehicle/terrain/crg_roads/${name}.crg`, import.meta.url));
// Same declaration and reason as terrain_crg.rs.
const TOL = 1e-9;
const MiB = 1 << 20;
let largest = 0;
const close = (a, b, tol, what) => {
    const e = Math.abs(a - b);
    largest = Math.max(largest, e);
    assert.ok(e <= tol, `${what}: ${a} vs ${b}`);
};
// Big-endian f32 records after the line of '$'.
const records = (bytes, channels) => {
    const text = new TextDecoder("latin1").decode(bytes);
    let start = text.indexOf("\n$$$$$$$$") + 1;
    start = text.indexOf("\n", start) + 1;
    const view = new DataView(bytes.buffer, bytes.byteOffset + start);
    const n = Math.floor((bytes.length - start) / (4 * channels));
    return Array.from({ length: n }, (_, i) => Array.from({ length: channels }, (_, j) => view.getFloat32(4 * (i * channels + j))));
};

// Straight road: uv maps to xy and the heights are the long sections.
const halfroundBytes = await road("halfround_10in");
const halfround = await createCrgTerrain(module, halfroundBytes, { name: "halfround_10in" });
let info = halfround.info();
assert.deepEqual([info.uRange, info.vRange, info.increments, info.length, info.width], [[0, 100], [-3, 3], [0.01, 3], 100, 6]);
assert.equal(info.closed, false);
const rows = records(halfroundBytes, 3);
for (const [i, v] of [[0, -3], [5012, 0], [5020, 3], [10000, 0]]) {
    const u = i * 0.01;
    const [x, y, z] = halfround.uvToXyz(u, v);
    close(x, u, TOL, "x"); close(y, v, TOL, "y");
    assert.equal(z, rows[i][(v + 3) / 3]);
}
const mean = 0.25 * (rows[5012][1] + rows[5012][2] + rows[5013][1] + rows[5013][2]);
close(halfround.uvToXyz(50.125, 1.5)[2], mean, 1e-12, "bilinear");
let [u, v] = halfround.xyToUv(42.3456, -1.25);
close(u, 42.3456, TOL, "u"); close(v, -1.25, TOL, "v");
// Clamped queries and the finite-difference normal.
const edge = halfround.getHeight([50.03, 3, 0]);
assert.equal(halfround.getHeight([50.03, 9, 5]), edge);
const clamped = halfround.getPoint([50.03, 9, 5]);
close(clamped[0], 50.03, TOL, "point x"); close(clamped[1], 3, TOL, "point y");
assert.equal(clamped[2], edge);
const at = [50, 0.4, 0], d = 0.05;
const z0 = halfround.getHeight(at), zf = halfround.getHeight([50.05, 0.4, 0]), zl = halfround.getHeight([50, 0.45, 0]);
const n = [-(zf - z0) * d, -(zl - z0) * d, d * d], norm = Math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2);
halfround.getNormal(at).forEach((c, k) => close(c, n[k] / norm, 1e-15, "normal"));
assert.equal(halfround.getCoefficientFriction(at), Math.fround(0.8));
halfround.setContactFrictionCoefficient(0.6);
assert.equal(halfround.getCoefficientFriction(at), Math.fround(0.6));
halfround.registerFrictionFunctor(p => p[0] * 0.01);
assert.equal(halfround.getCoefficientFriction(at), 0.5);
assert.throws(() => halfround.setContactFrictionCoefficient(NaN));
assert.equal(halfround.info().friction, Math.fround(0.6));
const wavefront = halfround.exportMeshWavefront();
assert.equal(wavefront["halfround_10in_mesh.obj"].split("\n").filter(l => l.startsWith("v ")).length, 30003);
assert.deepEqual(halfround.exportCurvesPovray(), {});

// Circle: the recorded end, closure and radius.
const circle = await createCrgTerrain(module, await road("circle_50m_left"), { name: "circle_50m_left", meshVisualization: false });
info = circle.info();
assert.deepEqual(info.uRange, [0, 313.8]);
assert.ok(info.closed);
assert.deepEqual(circle.uvToXyz(313.8, 0).slice(0, 2), [4.0017482788618354e-04, -1.9999961709593586e-01]);
const nodes = Array.from({ length: 1570 }, (_, i) => circle.uvToXyz(0.2 * i, 0));
const centre = [0, 1].map(c => nodes.reduce((s, p) => s + p[c], 0) / 1570);
const radius = nodes.reduce((s, p) => s + Math.hypot(p[0] - centre[0], p[1] - centre[1]), 0) / 1570;
assert.ok(Math.abs(radius - 314 / (2 * Math.PI)) < 1e-3, `radius ${radius}`);
for (let k = 0; k < 40; k++) {
    const [uk, vk] = [7.77 * k, -6 + 0.3 * k];
    const [x, y] = circle.uvToXyz(uk, vk);
    assert.ok(Math.abs(Math.hypot(x - centre[0], y - centre[1]) - (radius - vk)) < 1e-3);
    const [uu, vv] = circle.xyToUv(x, y);
    close(uu, uk, TOL, "u"); close(vv, vk, TOL, "v");
}
const line = circle.getRoadCenterLine();
assert.equal(line.length, 104);
assert.deepEqual(line[103], line[0]);
assert.equal(line[0][2], 0.2);
// The left edge (v = 6) lies inside the left turn, the right edge outside;
// the compiled class swaps them (CRGTerrain.cpp:390, 394).
const left = circle.getRoadBoundaryLeft(), right = circle.getRoadBoundaryRight();
assert.equal(left.length, 104);
const line0 = Math.hypot(nodes[0][0] - centre[0], nodes[0][1] - centre[1]);
for (const k of [0, 17, 60]) {
    assert.ok(Math.abs(Math.hypot(left[k][0] - centre[0], left[k][1] - centre[1]) - (line0 - 6)) < 1e-3);
    assert.ok(Math.abs(Math.hypot(right[k][0] - centre[0], right[k][1] - centre[1]) - (line0 + 6)) < 1e-3);
}
circle.setCompiledQuirks(true);
assert.deepEqual(circle.getRoadBoundaryLeft()[17], right[17]);
assert.deepEqual(circle.getRoadBoundaryRight()[17], left[17]);
circle.setCompiledQuirks(false);
const mesh = circle.getMesh();
assert.equal(mesh.vertices.length, 1570 * 61);
assert.deepEqual(mesh.vertices[1569 * 61 + 7], mesh.vertices[7]);
assert.deepEqual(mesh.faces.slice(0, 2), [[0, 61, 1], [1, 61, 62]]);
assert.equal(mesh.faces.length, 2 * 1569 * 60);
assert.deepEqual(circle.exportMeshWavefront(), {});
assert.deepEqual(Object.keys(circle.exportCurvesPovray()), ["circle_50m_left_left.inc", "circle_50m_left_right.inc"]);
assert.deepEqual(circle.roadsidePosts(), []);
circle.setRoadsidePostDistance(25);
const posts = circle.roadsidePosts();
assert.equal(posts.length, 12);
for (const [l, r] of posts) {
    assert.ok(Math.abs(Math.hypot(l[0] - centre[0], l[1] - centre[1]) - (radius - 6.1)) < 1e-3);
    assert.ok(Math.abs(Math.hypot(r[0] - centre[0], r[1] - centre[1]) - (radius + 6.1)) < 1e-3);
}
assert.throws(() => circle.setRoadsidePostDistance(NaN));
assert.equal(circle.roadsidePosts().length, 12);

// Banked and sloped, minimalist and double files.
const straight = await createCrgTerrain(module, await road("handmade_straight"));
assert.equal(straight.info().startHeading, 0);
assert.deepEqual(straight.info().startPosition, { position: [0, 0, 0], rotation: [1, 0, 0, 0] });
// The circle starts at the origin, heading along its first segment.
const start = circle.info();
// reference_line_start_phi of the header.
assert.equal(start.startHeading, 1.5767993927001953);
assert.deepEqual(start.startPosition.position, circle.uvToXyz(0, 0));
assert.deepEqual(start.startPosition.rotation, [Math.cos(start.startHeading / 2), 0, 0, Math.sin(start.startHeading / 2)]);
const minimal = await createCrgTerrain(module, await road("handmade_straight_minimalist"));
const double = await createCrgTerrain(module, await road("handmade_straight_double"));
const banked = await createCrgTerrain(module, await road("handmade_curved_banked_sloped"));
const curved = await createCrgTerrain(module, await road("handmade_curved"));
const curvedMinimal = await createCrgTerrain(module, await road("handmade_curved_minimalist"));
assert.deepEqual(curvedMinimal.info(), curved.info());
// `*missing*` takes the nearest valid value of its cross section (records 7 and 8).
assert.deepEqual([straight.uvToXyz(7, -1.5)[2], straight.uvToXyz(7, 1.5)[2], straight.uvToXyz(8, -1.5)[2]],
    [Math.fround(0.0111111), Math.fround(0.0222222), Math.fround(0.0111111)]);
assert.deepEqual(banked.info().uRange, [0, 22]);
assert.equal(banked.uvToXyz(0, -1.5)[2], 0);
for (let k = 0; k < 50; k++) {
    const [uk, vk] = [0.44 * k, -1.5 + 0.06 * k];
    assert.deepEqual(minimal.uvToXyz(uk, vk), straight.uvToXyz(uk, vk));
    assert.deepEqual(curvedMinimal.uvToXyz(uk, vk), curved.uvToXyz(uk, vk));
    assert.ok(Math.abs(double.uvToXyz(uk, vk)[2] - straight.uvToXyz(uk, vk)[2]) < 1e-7);
}

// Simplified mesh and the compiled quirk of CRGTerrain.cpp:160/459.
const simple = await createCrgTerrain(module, halfroundBytes, { name: "h", simplified: true, meshVisualization: false });
assert.equal(simple.getMesh().vertices.length, 10001 * 3);
simple.setCompiledQuirks(true);
assert.equal(simple.getMesh(), null);
assert.deepEqual(simple.exportMeshPovray(), {});
assert.ok(simple.info().compiledQuirks);
simple.setTexture("normal", "normal.png");
assert.deepEqual(simple.textures(), { diffuse: null, normal: "normal.png", roughness: null });
assert.throws(() => simple.setTexture("bump", "x.png"));

// Refusals: an x-referenced road, malformed headers; the road stays as it was.
const before = straight.info();
const text = new TextDecoder().decode(await road("handmade_straight"));
const refuse = async bytes => {
    assert.ok(!straight.wasm.crg_terrain_new(0, false, true));
    const name = new TextEncoder().encode("r");
    const buffer = new Uint8Array(straight.wasm.memory.buffer, straight.wasm.input_buffer(1 + bytes.length) >>> 0, 1 + bytes.length);
    buffer.set(name); buffer.set(bytes, 1);
    assert.ok(!straight.wasm.crg_terrain_new(1, false, true));
    await assert.rejects(createCrgTerrain(module, bytes));
};
await refuse(await road("handmade_arc"));
for (const [from, to] of [["REFERENCE_LINE_INCREMENT = 1.0", "REFERENCE_LINE_INCREMENT = 0"],
    ["REFERENCE_LINE_INCREMENT = 1.0", "REFERENCE_LINE_INCREMENT = nan"], ["#:LRFI", "#:XXXX"],
    ["REFERENCE_LINE_END_U     = 22.0", "REFERENCE_LINE_END_U     = 1e9"]]) {
    assert.ok(text.includes(from));
    await refuse(new TextEncoder().encode(text.replace(from, to)));
}
await refuse(new TextEncoder().encode(text.slice(0, -30)));
assert.deepEqual(straight.info(), before);
await assert.rejects(createCrgTerrain(module, halfroundBytes, { name: "x".repeat(257) }));
await assert.rejects(createCrgTerrain(module, halfroundBytes, { bogus: 1 }));
assert.equal(straight.wasm.crg_terrain_query(NaN, 0, 0), 0);
assert.equal(straight.wasm.crg_terrain_curve(3), 0);
assert.equal(straight.wasm.crg_terrain_export(4), 0);

// Limits: 2**21 values, 2**18 u nodes and 2**18 mesh vertices, each accepted
// at the limit and refused one row above, under 96 MiB of Wasm memory.
const krbi = (nodes, channels) => {
    const head = `$CT\nlimit\n$\n$ROAD_CRG\nreference_line_start_u = 0\nreference_line_end_u = ${(nodes - 1) * 0.5}\n` +
        `reference_line_increment = 0.5\nlong_section_v_right = -1\nlong_section_v_left = 1\nlong_section_v_increment = ${2 / (channels - 1)}\n$\n` +
        `$KD_DEFINITION\n#:KRBI\n${Array.from({ length: channels }, (_, j) => `D:long section ${j + 1},m\n`).join("")}$\n${"$".repeat(72)}\n`;
    const h = new TextEncoder().encode(head), size = Math.ceil(4 * nodes * channels / 80) * 80;
    const out = new Uint8Array(h.length + size);
    out.set(h);
    const view = new DataView(out.buffer, h.length);
    for (let i = 0; i < nodes * channels; i++) view.setFloat32(4 * i, (i % 7) * 0.01);
    for (let i = nodes * channels; i < size / 4; i++) view.setFloat32(4 * i, NaN);
    return out;
};
const big = await createCrgTerrain(module, krbi(1 << 18, 8), { name: "big" });
assert.deepEqual(big.info().uRange, [0, ((1 << 18) - 1) * 0.5]);
assert.equal(big.getMesh(), null);
assert.ok(big.wasm.memory.buffer.byteLength < 96 * MiB, `${big.wasm.memory.buffer.byteLength}`);
await assert.rejects(createCrgTerrain(module, krbi((1 << 18) + 1, 8)));
await assert.rejects(createCrgTerrain(module, krbi((1 << 18) + 1, 2)));
await assert.rejects(createCrgTerrain(module, krbi((1 << 17) + 1, 17)));
const meshRoad = await createCrgTerrain(module, krbi(1 << 17, 2), { name: "m" });
assert.equal(meshRoad.getMesh().vertices.length, 1 << 18);
assert.ok(meshRoad.wasm.memory.buffer.byteLength < 96 * MiB, `${meshRoad.wasm.memory.buffer.byteLength}`);
const over = await createCrgTerrain(module, krbi((1 << 17) + 1, 2), { name: "o" });
assert.equal(over.getMesh(), null);
// A text road at the value limit (LRFI, 10 bytes a value) and the file size limit.
const lrfi = (nodes, pad = 0, channels = 8) => {
    const head = `$CT\nlimit\n$\n$ROAD_CRG\nreference_line_end_u = ${(nodes - 1) * 0.5}\nreference_line_increment = 0.5\n` +
        `long_section_v_right = -1\nlong_section_v_left = 1\n$\n$KD_DEFINITION\n#:LRFI\n` +
        `${Array.from({ length: channels }, (_, j) => `D:long section ${j + 1},m\n`).join("")}$\n${"$".repeat(72)}\n`;
    const h = new TextEncoder().encode(head), lines = Math.ceil(channels * nodes / 8);
    const out = new Uint8Array(h.length + 81 * lines + pad).fill(32);
    out.set(h);
    const field = new TextEncoder().encode(" 0.0100000");
    for (let i = 0; i < channels * nodes; i++) out.set(field, h.length + 81 * Math.floor(i / 8) + 10 * (i % 8));
    for (let l = 0; l < lines; l++) out[h.length + 81 * l + 80] = 10;
    return out;
};
const text1 = lrfi(1 << 18);
const textRoad = await createCrgTerrain(module, text1, { name: "t" });
assert.equal(textRoad.uvToXyz(1000, 0.5)[2], Math.fround(0.01));
assert.ok(textRoad.wasm.memory.buffer.byteLength < 96 * MiB, `${textRoad.wasm.memory.buffer.byteLength}`);
const cap = 24 * MiB;
await createCrgTerrain(module, lrfi(1 << 18, cap - text1.length));
await assert.rejects(createCrgTerrain(module, lrfi(1 << 18, cap - text1.length + 1)));
console.log(`terrain_crg.mjs: ok, largest error ${largest.toExponential(3)}, memory ${(meshRoad.wasm.memory.buffer.byteLength / MiB).toFixed(1)} MiB`);
