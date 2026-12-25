// Replay fea-ffrf-component.{json,vtk,csv,txt} (ChFfrfReduction.h, ChFfrfComponentFile.cpp) through WebAssembly; see
// fea_ffrf_component.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { readFfrfComponent } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const TOLERANCE = 1e-13;
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const json = await fixture("fea-ffrf-component.json");
const rows = new Map((await fixture("fea-ffrf-component.csv")).trim().split("\n").map(l => {
    const [code, ...v] = l.split(",");
    return [+code, v.map(Number)];
}));
const texts = new Map((await fixture("fea-ffrf-component.txt")).trim().split("\n").map(l => l.split("\t")));
let worst = 0;
function compare(label, actual, expected) {
    assert.equal(actual.length, expected.length, label);
    const scale = Math.max(1e-300, ...expected.map(Math.abs));
    for (let i = 0; i < actual.length; i++) {
        const e = Math.abs(actual[i] - expected[i]) / scale;
        assert.ok(e <= TOLERANCE, `${label}[${i}]: ${e}`);
        worst = Math.max(worst, e);
    }
}
const beamValues = b => [...b.endA.force, ...b.endA.torque, ...b.endB.force, ...b.endB.torque, ...b.rotationA, ...b.rotationB];

const result = await readFfrfComponent(module, { name: "component.json", text: json });
assert.equal(result.writeFile(), json);
assert.equal(result.beamRecovery[0].elementIndex, 7);
assert.equal(result.model.boundaryRotations.length, 2);
assert.equal(result.beamRecovery[0].referenceRotation.length, 4);
assert.equal(result.beamRecovery[0].sectionShape.length, 1);
assert.deepEqual(result.solidRecovery, [{ elementIndex: 3, nodes: [2, 3, 4, 5] }]);
const f = rows.get(1), q = rows.get(0);
const frame = { position: f.slice(0, 3), rotation: f.slice(3, 7) };
const state = result.recover(frame, q);
compare("nodes", state.nodes.flatMap(n => [...n.position, ...n.rotation]), rows.get(2));
compare("beam", beamValues(state.beams[0]), rows.get(3));
const sections = [];
for (const eta of [-1, -0.35, 0, 0.6, 1]) {
    const w = state.beams[0].section(eta);
    sections.push(eta, ...w.force, ...w.torque, ...state.beams[0].sectionRotation(eta));
}
compare("sections", sections, rows.get(4));
compare("solid", state.solids[0], rows.get(5));
compare("beam recovery", beamValues(result.recoverBeam(0, frame, rows.get(6).slice(0, 12))), rows.get(6).slice(12));
const vtk = result.writeVtk(frame, q).split("\n"), expected = (await fixture("fea-ffrf-component.vtk")).split("\n");
assert.equal(vtk.length, expected.length);
vtk.forEach((line, i) => {
    const numbers = expected[i].split(" ").map(Number);
    if (expected[i] !== "" && numbers.every(Number.isFinite)) compare(expected[i], line.split(" ").map(Number), numbers);
    else assert.equal(line, expected[i]);
});

// Refusals, with the held result unchanged after each.
const message = f => { try { f(); return "ok"; } catch (e) { return e.message; } };
const u = rows.get(6).slice(0, 12);
assert.equal(message(() => result.recoverBeam(0, frame, [...u.slice(0, 9), 2, -2, 1.5])), texts.get("chart_cut"));
assert.equal(message(() => state.beams[0].section(1.5)), texts.get("section_above"));
assert.equal(message(() => state.beams[0].sectionRotation(-1.0000001)), texts.get("section_below"));
const variants = [
    ["not_json", "{", "x{"], ["trailing", "\n}\n", "\n} x\n"], ["format", "\"chrono-ffrf-component\"", "\"chrono-ffrf-other\""],
    ["version", "\"version\": 1", "\"version\": 2"],
    ["duplicate_key", "\"format\": \"chrono-ffrf-component\",", "\"format\": \"chrono-ffrf-component\", \"format\": \"x\","],
    ["missing_center", "\"reference_center\"", "\"reference_centre\""], ["center_size", "\"reference_center\": [", "\"reference_center\": [1.0, "],
    ["offsets_first", "\"node_dof_offsets\": [0,", "\"node_dof_offsets\": [1,"],
    ["offsets_stride", "\"node_dof_offsets\": [0, 6, 12,", "\"node_dof_offsets\": [0, 6, 10,"],
    ["rotation_unit", "1.0, 0.0, 0.0, 0.0", "1.5, 0.0, 0.0, 0.0"], ["boundary_repeat", "\"boundary_indices\": [0, 1]", "\"boundary_indices\": [0, 0]"],
    ["count_negative", "\"num_requested_modes\": 2", "\"num_requested_modes\": -2"],
    ["count_float", "\"num_dynamic_modes\": 2", "\"num_dynamic_modes\": 2.0"], ["psi_rows", "\"rows\": 24", "\"rows\": 23"],
    ["counts", "\"num_gravity_shapes\": 1", "\"num_gravity_shapes\": 0"], ["too_big", "980.25", "1e999"], ["nonnumeric", "980.25", "\"a\""],
    ["beam_node", "\"node_b\": 1", "\"node_b\": 2"], ["beam_range", "\"node_b\": 1", "\"node_b\": 6"],
    ["section_odd", "\"section_shape\": [[", "\"section_shape\": [[0.5, "], ["section_empty", "\"section_shape\": [[", "\"section_shape\": [], \"x\": [["],
    ["no_section", "\"section_shape\"", "\"section_shapes\""], ["tet_rotating", "\"nodes\": [2,", "\"nodes\": [0,"],
    ["tet_three", "\"nodes\": [2, 3, 4, 5]", "\"nodes\": [2, 3, 4]"], ["tet_range", "\"nodes\": [2,", "\"nodes\": [9,"],
    ["surface_mod3", "\"surface\": [2,", "\"surface\": [5, 2,"], ["surface_range", "\"surface\": [2,", "\"surface\": [6,"],
    ["beams_object", "\"beam_recovery\": [", "\"beam_recovery\": {}, \"y\": ["],
];
assert.equal(texts.size, 5 + variants.length);
for (const [label, find, replace] of variants) {
    const outcome = await readFfrfComponent(module, { text: json.replace(find, replace) }).then(() => "ok", e => e.message);
    assert.equal(outcome, texts.get(label), label);
}
const without = await readFfrfComponent(module, { text: json.replace("\n    \"surface\": [2, 3, 4, 2, 4, 5],", "") });
assert.deepEqual(without.surface.flat(), rows.get(7));

// One instance: a refused read keeps the held result; the limit is 4 MiB of document, and the largest worst-case
// document (all of it a list of one-digit numbers) stays below 96 MiB of memory.
const wasm = (await WebAssembly.instantiate(module, {})).exports;
const put = bytes => {
    const at = wasm.input_buffer(bytes.length) >>> 0;
    new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
};
const encoder = new TextEncoder();
put(encoder.encode("component.json" + json));
assert.equal(wasm.ffrf_component_read(14, json.length), 6);
const limit = 4 << 20;
const worstCase = encoder.encode("component.json" + "[" + "0,".repeat(limit / 2 - 2) + "0] ");
assert.equal(worstCase.length - 14, limit);
put(worstCase);
assert.equal(wasm.ffrf_component_read(14, limit), 0);
assert.ok(wasm.memory.buffer.byteLength < 96 << 20, `memory ${wasm.memory.buffer.byteLength}`);
const padded = new Uint8Array(limit + 1 + 14).fill(32);
padded.set(encoder.encode("component.json" + json));
put(padded);
assert.equal(wasm.ffrf_component_read(14, limit + 1), 0);
assert.equal(wasm.ffrf_component_write() > 0, true);
const size = wasm.ffrf_component_write();
assert.equal(new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, size)), json);
console.log(`fea_ffrf_component: ${texts.size} outcomes, largest relative error ${worst.toExponential(2)}, memory ${wasm.memory.buffer.byteLength >> 20} MiB`);
