// Replay fea-ffrf-nastran (ChFfrfNastranLoader.h) through WebAssembly; see fea_ffrf_nastran.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFfrfReduction, loadFfrfNastran } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = async name => new Uint8Array(await readFile(new URL(name, import.meta.url)));
const [bdf, op4, f06] = await Promise.all(["bdf", "op4", "f06"].map(e => file(`fea-ffrf-nastran.${e}`)));
const named = (b, o, f) => ({ bdf: { name: "v.bdf", bytes: b }, op4: { name: "v.op4", bytes: o }, f06: { name: "v.f06", bytes: f } });
const NAMES = ["grid_ids", "positions", "M", "K", "tetrahedra", "element_ids", "node_index"];
// The loader copies every number from the files: exact equality.
const expected = new Map((await readFile(new URL("fea-ffrf-nastran.csv", import.meta.url), "utf8")).trim().split("\n").map(l => {
    const [code, count, ...v] = l.split(",");
    assert.equal(+count, v.length);
    return [NAMES[+code], v.map(Number)];
}));
const model = await loadFfrfNastran(module, named(bdf, op4, f06));
assert.deepEqual(model.gridIds, expected.get("grid_ids"));
assert.deepEqual(model.positions.flat(), expected.get("positions"));
assert.deepEqual(model.mass.entries.flat(), expected.get("M"));
assert.deepEqual(model.stiffness.entries.flat(), expected.get("K"));
assert.deepEqual(model.tetrahedra.flatMap(t => [...t.nodes, t.youngModulus, t.poissonRatio]), expected.get("tetrahedra"));
assert.deepEqual(model.elementIds, expected.get("element_ids"));
assert.deepEqual([7, 41, 55].map(g => model.getNodeIndex(g)), expected.get("node_index"));
const texts = new Map((await readFile(new URL("fea-ffrf-nastran.txt", import.meta.url), "utf8")).trim().split("\n").map(l => l.split("\t")));
assert.throws(() => model.getNodeIndex(8), { message: texts.get("node_index_unknown") });
// The loaded model enters the reduction; these test matrices do not annihilate rigid motions.
await assert.rejects(createFfrfReduction(module, { ...model, boundary: [0, 1, 2] }), /does not annihilate all six rigid motions/);
// Malformed files, the same edits as fea_ffrf_nastran.rs, keep the previous model.
const text = new TextDecoder().decode(bdf);
const edits = {
    card_rbe2: text.replace("ENDDATA", "RBE2    1       7       123     12\nENDDATA"),
    wtmass: text.replace("ENDDATA", "PARAM,WTMASS,0.00259\nENDDATA"),
    ctetra10: text.replace("ENDDATA", "CTETRA,103,1,7,12,30,41,55\nENDDATA"),
    no_property: text.replace("ENDDATA", "CTETRA,104,9,7,12,30,41\nENDDATA"),
    bad_real: text.replace("GRID    12              1.0", "GRID    12              1.2.3"),
};
for (const [label, deck] of Object.entries(edits))
    await assert.rejects(loadFfrfNastran(module, named(deck, op4, f06)), { message: texts.get(label) }, label);
await assert.rejects(loadFfrfNastran(module, named(bdf, op4.slice(0, -7), f06)), { message: texts.get("op4_truncated") });
await assert.rejects(loadFfrfNastran(module, named(bdf, op4, "header\nno table here\n")), { message: texts.get("f06_no_table") });
// Size limits: a deck of exactly 8 MiB loads; one byte more is refused.
const limit = 8 << 20;
const padded = new Uint8Array(limit);
padded.fill(36, 0, limit - bdf.length - 1);
padded[limit - bdf.length - 1] = 10;
padded.set(bdf, limit - bdf.length);
const big = await loadFfrfNastran(module, named(padded, op4, f06));
assert.deepEqual(big.gridIds, model.gridIds);
const over = new Uint8Array(limit + 1);
over.set(padded, 1);
over[0] = 36;
await assert.rejects(loadFfrfNastran(module, named(over, op4, f06)), { message: `Nastran file v.bdf has ${limit + 1} bytes, above the limit ${limit} of this port` });
const wasm = (await WebAssembly.instantiate(module, {})).exports;
assert.equal(wasm.ffrf_nastran_get(0), 0);
assert.equal(wasm.ffrf_nastran_load(5000, 0, 0, 0, 0, 0), 0);
// The OUTPUT4 entry cap (MAX_OP4_ENTRIES, 2^19 nonzero entries) in a file near the 32 MiB limit: a dense KGG of size
// 2000 whose first `nonzero` values are 1. At the cap the file is read and lacks MGG; one entry more is refused. One
// instance stays below 96 MiB in both calls.
const entryCap = 1 << 19;
function denseKgg(n, nonzero) {
    const size = 32 + n * (20 + 8 * n) + 20;
    const out = new Uint8Array(size), view = new DataView(out.buffer);
    let at = 0;
    const record = (length, fill) => {
        view.setInt32(at, length, true);
        fill(at + 4);
        view.setInt32(at + 4 + length, length, true);
        at += length + 8;
    };
    record(24, o => { [n, n, 1, 2].forEach((v, i) => view.setInt32(o + 4 * i, v, true)); out.set(new TextEncoder().encode("KGG     "), o + 16); });
    for (let col = 0; col < n; col++)
        record(12 + 8 * n, o => {
            [col + 1, 1, 2 * n].forEach((v, i) => view.setInt32(o + 4 * i, v, true));
            for (let row = 0; row < n && col * n + row < nonzero; row++) view.setFloat64(o + 12 + 8 * row, 1, true);
        });
    record(12, o => view.setInt32(o, n + 1, true));
    assert.equal(at, size);
    return out;
}
const capped = new WebAssembly.Instance(module, {}).exports;
for (const [nonzero, message] of [
    [entryCap, "OUTPUT4 file v.op4 lacks KGG or MGG; export both (OUTPUT4 KGG,MGG,,,//-1/21)"],
    [entryCap + 1, `OUTPUT4 file v.op4 has more than ${entryCap} nonzero entries, above the limit of this port`],
]) {
    const kgg = denseKgg(2000, nonzero);
    assert.ok(kgg.length <= 32 << 20);
    const enc = new TextEncoder(), parts = [enc.encode("v.bdf"), bdf, enc.encode("v.op4"), kgg, enc.encode("v.f06"), f06];
    let at = capped.input_buffer(parts.reduce((n, p) => n + p.length, 0)) >>> 0;
    for (const p of parts) { new Uint8Array(capped.memory.buffer, at, p.length).set(p); at += p.length; }
    assert.equal(capped.ffrf_nastran_load(...parts.map(p => p.length)), 0);
    const error = capped.ffrf_reduction_error();
    assert.equal(new TextDecoder().decode(new Uint8Array(capped.memory.buffer, capped.surface_bytes() >>> 0, error)), message);
    assert.ok(capped.memory.buffer.byteLength < 96 << 20, `memory ${capped.memory.buffer.byteLength}`);
}
console.log(`fea_ffrf_nastran: model and rejections passed, memory ${capped.memory.buffer.byteLength >> 20} MiB at the OUTPUT4 entry cap`);
