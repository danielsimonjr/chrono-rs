// CRGTerrain (CRGTerrain.h) and its OpenCRG road through Wasm: replays
// terrain-crg.csv (src/tests/rust/terrain-crg.sh) in row order with the
// compiled quirks on, as terrain_crg.rs does; then EnableVerbose, GetGround,
// the refusals and the input and mesh limits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCrgTerrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const road = name => readFile(new URL(`../../data/vehicle/terrain/crg_roads/${name}.crg`, import.meta.url));
// Same declaration and reason as terrain_crg.rs.
const TOL = 1e-11;
const MiB = 1 << 20;

// Roads 0-40 and the variants 41-56, as FILES and variants() of terrain_crg.rs.
const FILES = ["Barber", "Horstwalde", "Nuerburgring", "RoadCourse", "RoadCourse_D", "circle_100m_left", "circle_100m_right",
    "circle_50m_left", "circle_50m_right", "detrended_rms_course_1in", "detrended_rms_course_1p5in", "detrended_rms_course_2in",
    "detrended_rms_course_3in", "detrended_rms_course_4in", "halfround_10in", "halfround_12in", "halfround_14in", "halfround_16in",
    "halfround_18in", "halfround_20in", "halfround_22in", "halfround_24in", "halfround_26in", "halfround_28in", "halfround_2in",
    "halfround_30in", "halfround_4in", "halfround_6in", "halfround_8in", "handmade_arc", "handmade_banked", "handmade_circle",
    "handmade_curved", "handmade_curved_banked_sloped", "handmade_curved_minimalist", "handmade_sloped", "handmade_sloped_opts",
    "handmade_straight", "handmade_straight_double", "handmade_straight_minimalist", "handmade_vtest"];
const STRAIGHT_ROAD = "$ROAD_CRG                                          ! crg road parameters";
const modes = (u, v, offsets) => {
    const e = [["BORDER_MODE_U = 2", `BORDER_MODE_U = ${u}`], ["BORDER_MODE_V = 2", `BORDER_MODE_V = ${v}`]];
    if (offsets) {
        e.splice(1, 0, ["BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25"]);
        e.push(["BORDER_OFFSET_V = 0.0", "BORDER_OFFSET_V = -0.125"]);
    }
    return e;
};
const opts = text => [[STRAIGHT_ROAD, `$ROAD_CRG_OPTS\n${text}$\n$ROAD_CRG`]];
const VARIANTS = [
    ["handmade_sloped_opts", modes(1, 1, true)],
    ["handmade_sloped_opts", modes(3, 3, true)],
    ["handmade_sloped_opts", modes(4, 4, true)],
    ["handmade_sloped_opts", modes(0, 0, false)],
    ["handmade_sloped_opts", [["BORDER_OFFSET_U = 0.0", "BORDER_OFFSET_U = 0.25"],
        ["REFLINE_CONTINUATION = 0", "REFLINE_CONTINUATION = 0\n  BORDER_SMOOTH_UBEG = 2.5\n  BORDER_SMOOTH_UEND = 4.0"]]],
    ["handmade_straight", opts("BORDER_MODE_U = 4\nBORDER_MODE_V = 3\nBORDER_OFFSET_V = 0.5\n")],
    ["handmade_straight", opts("BORDER_MODE_U = 3\nBORDER_MODE_V = 4\n")],
    ["handmade_straight", opts("BORDER_MODE_U = 0\nBORDER_MODE_V = 1\nBORDER_OFFSET_V = 0.5\n")],
    ["circle_50m_left", [["refline_continuation =   1.0000000000000000e+00", "refline_continuation =   1.0000000000000000e+00\nborder_mode_u = 1"]]],
    ["handmade_circle", opts("REFLINE_CONTINUATION = 1\n")],
    ["handmade_straight", [["REFERENCE_LINE_END_PHI   = 0.0",
        "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_START_S   = 0.02\nREFERENCE_LINE_START_B   = 0.05\nREFERENCE_LINE_START_Z   = 1.5"]]],
    ["handmade_sloped", [["REFERENCE_LINE_END_PHI   = 0.0", "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_END_Z     = 0.4"]]],
    ["handmade_curved", [["REFERENCE_LINE_END_PHI   = 0.0",
        "REFERENCE_LINE_END_PHI   = 0.0\nREFERENCE_LINE_END_X     = 21.5\nREFERENCE_LINE_END_Y     = 2.0"]]],
    ["handmade_straight", [[STRAIGHT_ROAD, "$ROAD_CRG_MODS\nGRID_NAN_OFFSET = 0.1\n$\n$ROAD_CRG"]]],
    ["handmade_circle", [[STRAIGHT_ROAD, "$ROAD_CRG_OPTS\nWARN_CURV_GLOBAL = 1\n$\n$ROAD_CRG"],
        ["LONG_SECTION_V_LEFT      = 1.50", "LONG_SECTION_V_LEFT      = 40.0"]]],
    ["handmade_circle", opts("WARN_CURV_LOCAL = 1\n")],
];
// Replace the first occurrence (in the text header of a binary file too).
const replace = (bytes, from, to) => {
    const f = new TextEncoder().encode(from);
    let at = -1;
    for (let i = 0; i + f.length <= bytes.length && at < 0; i++) {
        let k = 0;
        while (k < f.length && bytes[i + k] === f[k]) k++;
        if (k === f.length) at = i;
    }
    assert.ok(at >= 0, from);
    const t = new TextEncoder().encode(to), out = new Uint8Array(bytes.length - f.length + t.length);
    out.set(bytes.subarray(0, at)); out.set(t, at); out.set(bytes.subarray(at + f.length), at + t.length);
    return out;
};
const roadBytes = async r => {
    if (r < FILES.length) return [new Uint8Array(await road(FILES[r])), FILES[r]];
    const [base, edits] = VARIANTS[r - FILES.length];
    let bytes = new Uint8Array(await road(base));
    for (const [from, to] of edits) bytes = replace(bytes, from, to);
    return [bytes, `variant_${r}`];
};

const csv = await readFile(new URL("terrain-crg.csv", import.meta.url), "utf8");
const largest = new Map(), counts = new Map();
const all = (kind, got, want, what) => {
    assert.equal(got.length, want.length, what);
    got.forEach((g, k) => {
        const w = want[k];
        if (Number.isNaN(g) && Number.isNaN(w)) return;
        const e = Math.abs(g - w);
        largest.set(kind, Math.max(largest.get(kind) ?? 0, Number.isNaN(e) ? Infinity : e));
        assert.ok(e <= TOL, `${what} [${k}]: ${g} vs ${w}`);
    });
};
const flag = b => (b ? 1 : 0);
// The library rows use one instance per road, the terrain rows another, so
// that each search history sees the queries of the compiled program.
let current = -1, lib = null, terrain = null, mesh = null;
for (const line of csv.trim().split("\n")) {
    const row = line.split(",").map(Number), [r, kind] = row, v = row.slice(2);
    counts.set(kind, (counts.get(kind) ?? 0) + 1);
    const what = `road ${r} kind ${kind}: ${line}`;
    if (r !== current) {
        current = r;
        terrain = null;
        const [bytes, name] = await roadBytes(r);
        lib = await createCrgTerrain(module, bytes, { name, compiledQuirks: true }).catch(() => null);
    }
    if (kind === 0) {
        assert.equal(lib !== null, v[0] === 1, what);
        if (lib) {
            const i = lib.info();
            all(0, [...i.uRange, ...i.vRange, ...i.increments, flag(i.closed), ...i.closedRange], v.slice(1), what);
        }
    } else if (kind === 1) {
        const p = lib.uvToXyz(v[0], v[1]);
        all(1, [1, p.x, p.y, flag(p.z !== null), p.z ?? 0, 1, p.phi, p.curvature], v.slice(2), what);
    } else if (kind === 2) {
        all(2, [1, ...lib.xyToUv(v[0], v[1])], v.slice(2), what);
    } else if (kind === 10) {
        const [bytes, name] = await roadBytes(r);
        terrain = await createCrgTerrain(module, bytes, { name, simplified: v[0] === 1, meshVisualization: v[1] === 1, compiledQuirks: true });
        terrain.setRoadsidePostDistance(v[2]);
        const i = terrain.info(), s = i.startPosition;
        all(10, [i.length, i.width, flag(i.closed), i.startHeading, ...s.position, ...s.rotation, ...i.increments], v.slice(3), what);
        mesh = terrain.getMesh();
    } else if (kind === 13) {
        if (v.length === 2) {
            assert.deepEqual(mesh ? [mesh.vertices.length, mesh.faces.length] : [0, 0], v, what);
        } else {
            all(13, [...mesh.vertices[v[0]], ...mesh.uv[v[0]]], v.slice(1), what);
        }
    } else if (kind === 12) {
        const points = [terrain.getRoadCenterLine, terrain.getRoadBoundaryLeft, terrain.getRoadBoundaryRight][v[0]]();
        assert.equal(points.length, v[1], what);
        all(12, points[v[2]], v.slice(3), what);
    } else if (kind === 14) {
        const [l, rr] = terrain.roadsidePosts()[v[0]];
        all(14, [...l, ...rr], v.slice(1), what);
    } else if (kind === 15) {
        const g = terrain.getGround();
        assert.equal(g.name, "ground");
        all(15, [flag(g.fixed), flag(g.collide), ...g.position], v, what);
    } else if (kind === 11) {
        const q = terrain.query(v.slice(0, 3));
        all(11, [q.height, ...q.point, ...(q.normal ?? [NaN, NaN, NaN]), q.friction], v.slice(3), what);
    } else {
        assert.fail(what);
    }
}
for (const [kind, e] of [...largest].sort((a, b) => a[0] - b[0]))
    console.log(`terrain-crg.csv kind ${kind}: ${counts.get(kind)} rows, largest error ${e.toExponential(3)}`);
assert.equal(counts.get(0), FILES.length + VARIANTS.length);

// EnableVerbose: a stored flag, off for a new terrain (crgMsgSetLevel(None)).
const halfroundBytes = await road("halfround_10in");
const halfround = await createCrgTerrain(module, halfroundBytes, { name: "halfround_10in" });
assert.equal(halfround.verbose(), false);
halfround.enableVerbose(true);
assert.equal(halfround.verbose(), true);
halfround.enableVerbose(false);
assert.equal(halfround.info().verbose, false);
assert.throws(() => halfround.enableVerbose(1));
// GetGround: fixed, named "ground", at the origin, no collision shape.
const ground = halfround.getGround();
assert.deepEqual([ground.name, ground.fixed, ground.collide, ground.position], ["ground", true, false, [0, 0, 0]]);
// The single getters give the values of one query (each moves the search history).
const loc = [50.03, 0.4, 0], q = halfround.query(loc);
assert.equal(halfround.getHeight(loc), q.height);
assert.deepEqual(halfround.getPoint(loc), q.point);
assert.deepEqual(halfround.getNormal(loc), q.normal);
// ExportMeshWavefront, and ExportCurvesPovray only without mesh visualization.
const wavefront = halfround.exportMeshWavefront();
assert.equal(wavefront["halfround_10in_mesh.obj"].split("\n").filter(l => l.startsWith("v ")).length, 30003);
assert.deepEqual(halfround.exportCurvesPovray(), {});
const circle = await createCrgTerrain(module, await road("circle_50m_left"), { name: "circle_50m_left", meshVisualization: false });
assert.deepEqual(Object.keys(circle.exportCurvesPovray()), ["circle_50m_left_left.inc", "circle_50m_left_right.inc"]);
// Friction and its functor.
const at = [50, 0.4, 0];
assert.equal(halfround.getCoefficientFriction(at), Math.fround(0.8));
halfround.setContactFrictionCoefficient(0.6);
assert.equal(halfround.getCoefficientFriction(at), Math.fround(0.6));
halfround.registerFrictionFunctor(p => p[0] * 0.01);
assert.equal(halfround.getCoefficientFriction(at), 0.5);
assert.throws(() => halfround.setContactFrictionCoefficient(NaN));
assert.equal(halfround.info().friction, Math.fround(0.6));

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

// Refusals: reference line x and y channels, an include, malformed headers;
// the road stays as it was.
const straight = await createCrgTerrain(module, await road("handmade_straight"));
const before = straight.info();
const text = new TextDecoder().decode(await road("handmade_straight"));
const refuse = async bytes => {
    assert.ok(!straight.wasm.crg_terrain_new(0, false, true, false));
    const name = new TextEncoder().encode("r");
    const buffer = new Uint8Array(straight.wasm.memory.buffer, straight.wasm.input_buffer(1 + bytes.length) >>> 0, 1 + bytes.length);
    buffer.set(name); buffer.set(bytes, 1);
    assert.ok(!straight.wasm.crg_terrain_new(1, false, true, false));
    await assert.rejects(createCrgTerrain(module, bytes));
};
for (const [from, to] of [["D:long section 1,m", "D:reference line x,m\nD:reference line y,m\nD:long section 1,m"],
    [STRAIGHT_ROAD, "$ROAD_CRG_FILE\nother.crg\n$\n$ROAD_CRG"], ["REFERENCE_LINE_INCREMENT = 1.0", "REFERENCE_LINE_INCREMENT = 0"],
    ["REFERENCE_LINE_INCREMENT = 1.0", "REFERENCE_LINE_INCREMENT = nan"], ["D:long section 1,m", "D:long section 1,cm"],
    ["$$$$$$$$10", "%%%%%%%%10"]]) {
    assert.ok(text.includes(from));
    await refuse(new TextEncoder().encode(text.replace(from, to)));
}
assert.deepEqual(straight.info(), before);
await assert.rejects(createCrgTerrain(module, halfroundBytes, { name: "x".repeat(257) }));
await assert.rejects(createCrgTerrain(module, halfroundBytes, { bogus: 1 }));
assert.equal(straight.wasm.crg_terrain_query(NaN, 0, 0), 0);
assert.equal(straight.wasm.crg_terrain_curve(3), 0);
assert.equal(straight.wasm.crg_terrain_get(3, 0, 0, 0), 0);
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
assert.equal(textRoad.uvToXyz(1000, 0.5).z, Math.fround(0.01));
assert.ok(textRoad.wasm.memory.buffer.byteLength < 96 * MiB, `${textRoad.wasm.memory.buffer.byteLength}`);
const cap = 24 * MiB;
await createCrgTerrain(module, lrfi(1 << 18, cap - text1.length));
await assert.rejects(createCrgTerrain(module, lrfi(1 << 18, cap - text1.length + 1)));
console.log(`terrain_crg.mjs: ok, memory ${(meshRoad.wasm.memory.buffer.byteLength / MiB).toFixed(1)} MiB`);
