// ChOutputFMU and AddFmuVisualShapes through Wasm against fmi2-visual-shapes.csv
// (src/tests/rust/fmi2-visual-shapes.sh): the description rows and values agree
// exactly, the moved frames within 1e-15, and the refusals of the compiled class.
// Usage: node rust/tests/fmi2_visual_shapes.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { fmi2ArchiveVariables, fmi2VisualShapes } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const lines = readFileSync(new URL("fmi2-visual-shapes.csv", import.meta.url), "utf8").trim().split("\n");
const rows = (c, kind) => lines.map(l => l.split(",")).filter(f => f[0] === c && f[1] === kind)
    .map(f => kind === "get" ? [f[2], f.slice(3).join(",")] : f.slice(2));
const vars = result => result.rows.filter(r => r[0] === "var").map(r => r.slice(1));

const real = (name, value) => ({ name, type: "real", value });
const inner = () => [real("a", 1.5), { name: "list", type: "array", value: [{ type: "real", value: 2 }, { type: "real", value: -3.25 }] }];
const outer = [
    real("x", 0.125),
    { name: "f", type: "float", value: 0.1 },
    { name: "flag", type: "bool", value: true, causality: "input", variability: "discrete" },
    { name: "count", type: "int", value: -7, causality: "parameter", variability: "fixed" },
    { name: "letter", type: "char", value: 65, variability: "discrete" },
    { name: "big", type: "unsigned", value: 4000000000, variability: "tunable" },
    { name: "wide", type: "unsigned_long", value: 5000000000, variability: "discrete" },
    { name: "huge", type: "unsigned_long", value: 12345678901234, variability: "constant" },
    { name: "label", type: "string", value: "tag 7", causality: "parameter", variability: "fixed" },
    { ...real("gain", 2), causality: "parameter", variability: "tunable" },
    { ...real("in", 3), causality: "input" },
    { name: "inner", type: "object", value: inner() },
    { name: "nested", type: "array", value: [{ type: "object", value: inner() }, { type: "object", value: inner() }] },
];
const archive = await fmi2ArchiveVariables(wasm, [real("root_x", -0.5), { name: "outer", type: "object", value: outer },
    { name: "root_f", type: "float", value: 0.25 }, { name: "mode", type: "enum" }]);
assert.deepEqual(vars(archive), rows("archive", "var"));
for (const [name, want] of rows("archive", "get")) {
    const got = archive.values.get(name);
    assert.equal(typeof got === "string" ? got : String(Number(got)), typeof got === "string" ? want : String(Number(want)), name);
}
// A continuous int is refused as the compiled class refuses it.
const message = rows("archive-integer", "reject")[0][0];
await assert.rejects(fmi2ArchiveVariables(wasm, [{ name: "bad", type: "object", value: [real("before", 1), { name: "n", type: "int", value: 2 }] }]),
    { message });
for (const bad of [[{ name: "n", type: "int", value: 2.5, variability: "discrete" }], [{ name: "n", type: "nope" }],
    [{ name: "n", type: "real", value: 1, causality: "sideways" }], [{ type: "real", value: 1 }]])
    await assert.rejects(fmi2ArchiveVariables(wasm, bad));

const frame = f => f.map(Number);
const shapes = rows("visual", "shape");
const items = rows("visual", "item").map(r => ({
    name: r[1], identifier: Number(r[2]), customName: r[3], frame: frame(r.slice(5)),
    shapes: Number(r[4]) < 0 ? null : shapes.filter(s => s[0] === r[0]).map(s => ({ class: s[1], frame: frame(s.slice(2)) })),
}));
const registered = await fmi2VisualShapes(wasm, items);
assert.deepEqual(vars(registered), rows("visual", "var"));
const moves = rows("visual", "move").map(m => ({ identifier: items[Number(m[0])].identifier, frame: frame(m.slice(1)) }));
const moved = await fmi2VisualShapes(wasm, items, { moves });
let largest = 0;
for (const [name, before, after] of rows("visual", "value")) {
    largest = Math.max(largest, Math.abs(registered.values.get(name) - Number(before)), Math.abs(moved.values.get(name) - Number(after)));
}
assert.ok(largest <= 1e-15, `largest error ${largest}`);
// The stand-in shapes archive nothing, so the compiled function runs to its end for them; a real box throws.
assert.deepEqual(vars(await fmi2VisualShapes(wasm, items, { compiledQuirks: true })), rows("visual", "var"));
const realBox = { name: "real", identifier: 1, frame: [0, 0, 0, 1, 0, 0, 0],
    shapes: [{ class: "ChVisualShapeBox", frame: [0, 0, 0, 1, 0, 0, 0], archive: { parameters: [1, 2, 3] } }] };
await assert.rejects(fmi2VisualShapes(wasm, [realBox], { compiledQuirks: true }), { message: rows("visual-real", "reject")[0][0] });
await assert.rejects(fmi2VisualShapes(wasm, [{ ...items[0], frame: [0, 0, 0] }]));

// The members of real shapes (the "members" case): the archived flags and geometry under VISUALIZER[i].shape, the
// flags as discrete Booleans since FMI 2 allows only a Real to be continuous.
const unit = [0, 0, 0, 1, 0, 0, 0];
const real3 = [["ChVisualShapeBox", [1, 2, 3]], ["ChVisualShapeBox", [0.5, 1.25, 4], { visible: false, mutable: true, doubleFaced: true }],
    ["ChVisualShapeSphere", [0.7]], ["ChVisualShapeEllipsoid", [0.5, 1.25, -1.5]], ["ChVisualShapeCylinder", [0.4, 1.5]],
    ["ChVisualShapeCapsule", [0.3, 0.8]], ["ChVisualShapeBarrel", [-0.5, 0.75, 0.75, 0.125, -0.125]]]
    .map(([cls, parameters, flags = {}]) => ({ class: cls, frame: unit, archive: { ...flags, parameters } }));
const realItem = { name: "real", identifier: 3, customName: "", frame: unit, shapes: real3 };
const members = await fmi2VisualShapes(wasm, [realItem]);
const memberVars = new Map(vars(members).map(v => [v[1], v]));
const wanted = rows("members", "member");
assert.equal(wanted.length, 46);
for (const [, name, type, , , value] of wanted) {
    if (type === "Enum") { assert.ok(!memberVars.has(name), name); continue; }
    const v = memberVars.get(name);
    assert.deepEqual([v[3], v[4], v[5]], [type, "local", type === "Real" ? "continuous" : "discrete"], name);
    assert.equal(Number(members.values.get(name)), Number(value), name);
}
assert.equal(memberVars.size, 1 + 40 + 70);
await assert.rejects(fmi2VisualShapes(wasm, [realItem], { compiledQuirks: true }), { message: rows("visual-unversioned", "reject")[0][0] });
for (const bad of [{ class: "ChVisualShapeSphere", frame: unit, archive: { parameters: [1, 2] } },
    { class: "ChVisualShapeCone", frame: unit, archive: { parameters: [1] } },
    { class: "ChVisualShapeBox", frame: unit, archive: { parameters: [1, 2, NaN] } },
    { class: "ChVisualShapeBox", frame: unit, archive: { parameters: [1, 2, 3], visible: 1 } }])
    await assert.rejects(fmi2VisualShapes(wasm, [{ ...realItem, shapes: [bad] }]));

// The input limit: 1 MiB of JSON is read, one byte more is refused, and the
// Wasm memory stays below 96 MiB.
const filler = n => ({ entries: [{ name: "s", type: "string", value: "x".repeat(n), causality: "parameter", variability: "fixed" }] });
const base = JSON.stringify(filler(0)).length;
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const call = input => {
    const bytes = new TextEncoder().encode(JSON.stringify(input));
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.fmi2_output(0, 0);
};
assert.ok(call(filler((1 << 20) - base)) > 1 << 20);
assert.ok(call(filler((1 << 20) - base + 1)) < 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 1024 * 1024, `${raw.memory.buffer.byteLength} bytes`);
await assert.rejects(fmi2ArchiveVariables(wasm, filler((1 << 20) - base + 1).entries), /1 MiB/);
console.log(`fmi2 visual shapes: ${lines.length} rows, largest frame error ${largest}`);
