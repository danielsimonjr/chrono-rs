// ChVisualModel::Erase, EnableWireframe(bool), AddShapeFEA, GetNumShapesFEA, GetShapesFEA,
// GetShapeFEA and Clear through Wasm, against src/tests/rust/assets-visual-model.sh. Lines are
// compared as text (exact).
// node rust/tests/assets_visual_model.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVisualModel, feaDataTypes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("assets-visual-model.txt", import.meta.url), "utf8");
const line = prefix => {
    const found = table.split("\n").find(l => l.startsWith(prefix));
    assert.ok(found !== undefined, prefix);
    return found.slice(prefix.length);
};
const identity = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };

// Meshes A, B, C and D; instances A(x=1), B(x=2), A(x=3) and C(x=4) in wireframe.
async function model() {
    const m = await createVisualModel(module);
    const material = m.addMaterial({ diffuse: [0.5, 0.5, 0.5] });
    const meshes = [0, 1, 2, 3].map(() => m.addMesh({ positions: [0, 0, 0, 1, 0, 0, 0, 1, 0], indices: [0, 1, 2] }, material));
    for (const [mesh, x, wireframe] of [[0, 1, false], [1, 2, false], [0, 3, false], [2, 4, true]]) {
        m.addInstance(meshes[mesh], { wireframe, position: [x, 0, 0], rotation: [1, 0, 0, 0] });
    }
    return m;
}
const listing = m => {
    const { instances } = m.snapshot(identity);
    return [instances.length, ...instances.flatMap(p => ["ABCD"[p.mesh], p.position[0], Number(p.wireframe)])].join(" ");
};

for (const [mesh, name] of ["A", "B", "C", "D"].entries()) {
    const expected = line(`erase ${name} `);
    const quirks = await model();
    assert.equal(quirks.erase(mesh, { compiledQuirks: true }), mesh < 3 ? 1 : 0);
    assert.equal(listing(quirks), expected, name);
    // The documented behaviour erases every instance; it differs only for A.
    const documented = await model();
    const removed = documented.erase(mesh);
    if (name === "A") {
        assert.equal(removed, 2);
        assert.equal(listing(documented), "2 B 2 0 C 4 1");
    } else {
        assert.equal(listing(documented), expected, name);
    }
}
for (const value of [true, false]) {
    const m = await model();
    m.enableWireframe(value);
    assert.equal(m.snapshot(identity).instances.map(p => Number(p.wireframe)).join(" "), line(`wireframe ${Number(value)} `));
}

const m = await model();
assert.equal(m.addShapeFea(), 0);
assert.equal(m.addShapeFea({ data: "speed", range: [-2.5, 7.25], colormap: "Viridis", color: [1, 0.5, 0.25], smooth: true, shrink: 0.75 }), 1);
const shapes = m.getShapesFea();
const second = m.getShapeFea(1);
assert.deepEqual(second, { data: "speed", smooth: true, shrink: 0.75, undeformed: false, range: [-2.5, 7.25],
    colormap: "Viridis", color: [1, 0.5, 0.25] });
const text = [m.getNumShapesFea(), ...shapes.map(s => feaDataTypes.indexOf(s.data)), Number(JSON.stringify(shapes[1]) === JSON.stringify(second))].join(" ");
assert.equal(text, line("fea "));
assert.equal(String(m.getNumShapes()), line("shapes "));
// Rejections leave the model unchanged.
assert.throws(() => m.addShapeFea({ data: "speedNorm" }), RangeError);
assert.throws(() => m.addShapeFea({ range: [0, NaN] }), RangeError);
assert.throws(() => m.addShapeFea({ colormap: "Rainbow" }), RangeError);
assert.throws(() => m.getShapeFea(2), RangeError);
const third = await model();
third.addShapeFea({ undeformed: true });
assert.deepEqual([third.getShapeFea(0).undeformed, third.getShapeFea(0).smooth], [true, false]);
// The export refuses what the wrapper does not send: a short buffer, a data type or colormap
// that is not an index, a flag other than 0 and 1, and numbers that are not finite.
const raw = (await WebAssembly.instantiate(module, {})).exports;
const add = settings => {
    const offset = raw.mesh_values(settings.length) >>> 0;
    new Float64Array(raw.memory.buffer, offset, settings.length).set(settings);
    return raw.visual_fea_add();
};
const good = [8, 1, 0.5, 0, -1, 2, 1, 0.25, 0.5, 1];
assert.equal(add(good), 0);
for (const [at, value] of [[0, NaN], [0, -5], [0, 1.5], [0, 1e9], [1, NaN], [1, 2], [2, Infinity], [3, NaN],
    [4, NaN], [5, Infinity], [6, NaN], [6, -1], [6, 0.5], [6, 1e9], [7, NaN], [9, Infinity]]) {
    assert.equal(add(good.with(at, value)), -1, `${at}: ${value}`);
}
assert.equal(add(good.slice(0, 9)), -1);
assert.equal(raw.visual_fea_count(), 1);
assert.throws(() => m.erase(-1), RangeError);
assert.throws(() => m.enableWireframe(1), RangeError);
assert.equal(m.getNumShapesFea(), 2);
m.clear();
assert.equal(m.snapshot(identity).instances.length, 0);
assert.equal(`${m.getNumShapes()} ${m.getNumShapesFea()}`, line("clear "));
assert.equal(m.addInstance(0, identity), 0);
console.log("assets_visual_model: 4 erase cases, 2 wireframe cases, 2 FEA shapes, clear; exact");
