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
console.log("fea_ffrf_nastran: model and rejections passed");
