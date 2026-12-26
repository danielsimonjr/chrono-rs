// The archives of the classes of chrono/assets, ChGlyphs, the symbols of ChVisualShapeFEA and
// ChVisualShapeSurface through Wasm, against src/tests/rust/assets-archive.sh, which describes the files.
// Tolerance, declared before the comparison: every value is exact.
// node rust/tests/assets_archive.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { assetClasses, createGlyphs, createGlyphShape, createSurfaceShape, createVisualModel, createVisualModelInstance,
    defaultAsset, feaGlyphTypes, glyphDrawModes, readAssetArchive, writeAssetArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("assets-archive.txt", import.meta.url), "utf8");
const cases = table.slice(2).split("\n@ ").map(block => {
    const end = block.indexOf("\n"), mark = block.indexOf("\n= ");
    const [result, ...again] = block.slice(mark + 3).split("\n");
    return { name: block.slice(0, end), text: block.slice(end + 1, mark), result, again: again.join("\n") };
});
const find = name => cases.find(c => c.name === name);

// The tokens of a JSON text, with every number as a number: a parsed object would hide the repeated key of
// ChVisualShapeFEA and the order of the members.
const tokens = text => text.match(/"(?:[^"\\]|\\.)*"|-?\d[\d.eE+-]*|true|false|null|[{}[\]:,]/g)
    .map(t => (/^[-\d]/.test(t) ? Number(t) : t));
const same = (ours, theirs, name) => assert.deepEqual(tokens(ours), tokens(theirs), name);

// Every class, read, changed into a plain record and written again.
assert.equal(cases.length, 57);
for (const { name, text, result } of cases) {
    if (name === "ChColormap") {
        assert.match(result, /^error/);
        await assert.rejects(readAssetArchive(module, text));
        same(await writeAssetArchive(module, { type: name, m_type: "PLASMA" }, { compiledQuirks: true }), text, name);
        const own = await writeAssetArchive(module, { type: name, m_type: "PLASMA" });
        assert.deepEqual(await readAssetArchive(module, own), { type: name, m_type: "PLASMA" });
        continue;
    }
    const record = await readAssetArchive(module, text);
    same(await writeAssetArchive(module, record, { compiledQuirks: true }), text, name);
    const own = await writeAssetArchive(module, record);
    assert.deepEqual(await readAssetArchive(module, own), record, name);
}

// The defaults of every class.
let defaults = 0;
for (const type of assetClasses) {
    const record = await defaultAsset(module, type);
    assert.equal(record.type, type);
    const reference = find(type);
    if (!reference || type === "ChColormap") continue;
    same(await writeAssetArchive(module, record, { compiledQuirks: true }), reference.text, type);
    defaults++;
}
assert.equal(defaults, assetClasses.length - 2);
assert.deepEqual(await defaultAsset(module, "ChTexture"), { type: "ChTexture", m_filename: "", m_scale: { x: 1, y: 1 } });
await assert.rejects(defaultAsset(module, "ChVisualShape"));

// Members by name, and shared objects.
{
    const barrel = await readAssetArchive(module, find("barrel").text);
    assert.deepEqual([barrel.Hlow, barrel.Hsup, barrel.Rvert, barrel.Rhor, barrel.Roffset], [-.5, .6, .35, .2, .2]);
    const material = await readAssetArchive(module, find("material").text);
    assert.deepEqual([material.Ns, material.d, material.illum, material.kd_texture],
        [33.3, .65, 4, { m_filename: "kd.png", m_scale: { x: .5, y: .1 } }]);
    const { m_shapes: [a, b, c] } = await readAssetArchive(module, find("model").text);
    assert.ok(a.shape === c.shape && a.shape !== b.shape);
    assert.ok(a.shape.material_list[0] === a.shape.material_list[2]);
    assert.ok(c.wireframe && !a.wireframe);
    // What C++ reads from its own FEA shape.
    const fea = find("ChVisualShapeFEA");
    const read = async options => (await readAssetArchive(module, fea.text, options)).fem_glyph;
    assert.deepEqual([await read(), await read({ compiledQuirks: true })], ["NONE", "NODE_DOT_POS"]);
    same(await writeAssetArchive(module, await readAssetArchive(module, fea.text, { compiledQuirks: true }),
        { compiledQuirks: true }), fea.again, "fea");
}

// The glyph shape against the archives of the C++ setters.
const glyphRecord = shape => {
    const v3 = d => Array.from({ length: d.length / 3 }, (_, i) => ({ x: d[3 * i], y: d[3 * i + 1], z: d[3 * i + 2] }));
    const cells = { scalar: d => d, vector: v3,
        color: d => v3(d).map(({ x, y, z }) => ({ R: Math.fround(x), G: Math.fround(y), B: Math.fround(z) })),
        quaternion: d => Array.from({ length: d.length / 4 }, (_, i) =>
            Object.fromEntries([0, 1, 2, 3].map(k => [`e${k}`, d[4 * i + k]]))) };
    return { points: v3(shape.getPoints()), draw_mode: shape.getDrawMode(), zbuffer_hide: shape.getZbufferHide(),
        m_properties: shape.getProperties().map(({ name, kind, data, min, max }) =>
            ({ name, data: cells[kind](data), min, max })) };
};
async function sameGlyphs(shape, name) {
    const { points, draw_mode, zbuffer_hide, m_properties } = await readAssetArchive(module, find(name).text);
    const plain = m_properties.map(({ type, data, ...p }) => ({ ...p, data: data.map(c =>
        (typeof c === "object" && "R" in c ? { R: Math.fround(c.R), G: Math.fround(c.G), B: Math.fround(c.B) } : c)) }));
    const ours = glyphRecord(shape);
    assert.deepEqual(JSON.parse(JSON.stringify(ours)),
        JSON.parse(JSON.stringify({ points, draw_mode, zbuffer_hide, m_properties: plain.map(({ name, data, min, max }) =>
            ({ name, data, min, max })) })), name);
}
const axisTurn = axis => [Math.cos(.25), ...axis.map(x => x * Math.sin(.25))];
{
    const points = await createGlyphShape(module);
    points.setGlyphPoint(1, [1, 2, 3], [.1, .2, .3]);
    points.setZbufferHide(false);
    await sameGlyphs(points, "glyph points");
    const arrows = await createGlyphShape(module);
    arrows.setGlyphVectorLocal(0, [1, 2, 3], [4, 5, 6], axisTurn([0, 0, 1]));
    arrows.setGlyphVector(2, [1, 0, 0], [0, 0, .1], [0, 1, 0]);
    await sameGlyphs(arrows, "glyph vectors");
    const frames = await createGlyphShape(module);
    frames.setGlyphCoordsys(0, { position: [1, 2, 3], rotation: axisTurn([0, 1, 0]) });
    await sameGlyphs(frames, "glyph frames");
    const tensors = await createGlyphShape(module);
    tensors.setGlyphTensor(0, [1, 2, 3], axisTurn([1, 0, 0]), [3, -2, 1]);
    const heat = { name: "heat", kind: "scalar", data: [7.5], min: -1, max: 9 };
    tensors.addProperty(heat);
    await sameGlyphs(tensors, "glyph tensors");
    assert.deepEqual(tensors.getProperties()[2], heat);

    // The buffers are those of the batch renderer.
    const batch = await createGlyphs(module);
    assert.deepEqual(arrows.irrlicht({ vectorScale: .5 }), batch.irrlicht({ mode: "vector", vectorScale: .5, items: [
        { position: [1, 2, 3], vector: [4, 5, 6] }, { position: [0, 0, 0], vector: [0, 0, 0], color: [1, 1, 1] },
        { position: [1, 0, 0], vector: [0, 0, .1], color: [0, 1, 0] }] }));

    assert.equal(arrows.getGlyphsSize(), .002);
    arrows.setGlyphsSize(.5);
    arrows.reserve(1);
    arrows.reserve(2);
    assert.equal(arrows.getNumberOfGlyphs(), 2);
    const properties = arrows.getProperties();
    assert.deepEqual([properties[0].data, properties[2].data.slice(3)], [[4, 5, 6, 0, 0, 0], [1, 1, 1]]);
    const state = () => JSON.stringify([glyphRecord(arrows), arrows.getGlyphsSize()]);
    const before = state();
    const most = Math.floor((1 << 21) / 13);
    for (const bad of [
        () => arrows.setGlyphsSize(-1), () => arrows.setGlyphsSize(NaN), () => arrows.setDrawMode("GLYPH_LINE"),
        () => arrows.setGlyphPoint(7, [NaN, 0, 0]), () => arrows.setGlyphPoint(7, [0, 0, 0], [2, 0, 0]),
        () => arrows.setGlyphPoint(-1, [0, 0, 0]), () => arrows.setGlyphPoint(1e9, [0, 0, 0]),
        () => arrows.setGlyphVectorLocal(0, [0, 0, 0], [0, 0, 0], [1, 0, 0]),
        () => arrows.addProperty(heat), () => arrows.setZbufferHide(1), () => arrows.reserve(most + 1),
        () => arrows.updateFea([{ position: [0, 0, 0] }], { glyphType: "NODE" }),
        () => arrows.updateFea([{ position: [0, 0, 0], vector: [1e300, 0, 0] }], { glyphType: "NODE_VECT_SPEED", scale: 1e300 }),
    ]) {
        assert.throws(bad);
        assert.equal(state(), before);
    }
    arrows.reserve(most);
    assert.equal(arrows.getNumberOfGlyphs(), most);
    assert.throws(() => arrows.irrlicht());
    assert.ok(arrows.memoryBytes() < 96 * 1024 * 1024, `${arrows.memoryBytes()}`);
    console.log(`largest glyph shape: ${(arrows.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
    for (const mode of glyphDrawModes) {
        points.setDrawMode(mode);
        assert.equal(points.getDrawMode(), mode);
    }
}

// The symbols of ChVisualShapeFEA::Update for every glyph type.
{
    const lines = (await readFile(new URL("assets-archive-fea.csv", import.meta.url), "utf8")).trim().split("\n")
        .map(l => l.split(",")).map(([kind, ...v]) => [kind, v.map(Number)]);
    const rows = kind => lines.filter(l => l[0] === kind).map(l => l[1]);
    const nodes = kind => {
        const out = [];
        for (const r of rows(kind)) out[r[0]] = { position: r.slice(1, 4), vector: r.slice(4, 7) };
        for (const r of rows("frame")) out[r[0]] = { position: r.slice(1, 4), rotation: r.slice(4, 8) };
        return out;
    };
    // C++ turns the directions of the stress a second time: the last nine columns.
    const tetrahedra = kind => rows(kind).map(r => ({ position: r.slice(1, 4), principal: [0, 1, 2].map(i =>
        ({ value: r[4 + 4 * i], direction: kind === "stress" ? r.slice(16 + 3 * i, 19 + 3 * i) : r.slice(5 + 4 * i, 8 + 4 * i) })) }));
    const inputs = [nodes("node"), nodes("node"), nodes("node"), nodes("node"), nodes("node_accel"), tetrahedra("strain"),
        tetrahedra("stress"), rows("gradient").map(r => ({ position: r.slice(1, 4), vector: r.slice(4, 7) }))];
    const shape = await createGlyphShape(module);
    for (const [i, glyphType] of feaGlyphTypes.entries()) {
        shape.updateFea(inputs[i], { glyphType, scale: .7, thickness: .03, color: [.4, .5, .6], zbufferHide: false,
            data: glyphType === "ELEM_TENS_STRESS" ? "speed" : "surface", range: [-.1, .3], meshColor: [.1, .2, .3] });
        await sameGlyphs(shape, `update ${glyphType}`);
        assert.equal(shape.getGlyphsSize(), .03);
    }
}

// ChVisualShapeSurface.
{
    const reference = await readAssetArchive(module, find("surface").text);
    const shape = await createSurfaceShape(module);
    assert.equal(shape.getSurfaceGeometry(), null);
    assert.throws(() => shape.getBoundingBox());
    shape.setSurfaceGeometry(reference.gsurface);
    shape.setWireframe(true);
    shape.setResolution([7, 9]);
    const before = shape.toRecord();
    assert.throws(() => shape.setResolution([0, 9]));
    assert.throws(() => shape.setWireframe("yes"));
    assert.throws(() => shape.setSurfaceGeometry({ type: "ChLineSegment" }));
    assert.deepEqual(shape.toRecord(), before);
    assert.deepEqual(shape.getSurfaceGeometry(), reference.gsurface);
    assert.deepEqual({ ...before, is_visible: false, is_mutable: true, is_double_faced: true }, reference);
    assert.deepEqual([shape.isWireframe(), shape.getResolution()], [true, [7, 9]]);
    const { min, max } = shape.getBoundingBox();
    assert.deepEqual([min, max], [Array(3).fill(Number.MAX_VALUE), Array(3).fill(-Number.MAX_VALUE)]);
    const given = await createSurfaceShape(module, reference.gsurface);
    assert.deepEqual(given.getSurfaceGeometry(), reference.gsurface);
}

// ChVisualModelInstance: two owners of one model.
{
    const model = await createVisualModel(module);
    const [one, two] = await Promise.all([createVisualModelInstance(model), createVisualModelInstance(model)]);
    assert.ok(one.getModel() === model && two.getModel() === model);
    assert.deepEqual(one.update({ position: [1, 2, 3], rotation: [1, 0, 0, 0] }).instances, []);
    await assert.rejects(createVisualModelInstance({}));
}

// Rejections, and the longest text of 2 MiB.
{
    const { text } = find("camera");
    const bad = [text.replace("ChCamera", "ChCamara"), text.replace("1.25", "1e999"), text.slice(0, -2), "{}", "",
        text.replace('"_version_ChCamera"\t: 0', '"_version_ChCamera"\t: 1')];
    for (const t of bad) {
        assert.notEqual(t, text);
        await assert.rejects(readAssetArchive(module, t));
    }
    const camera = await readAssetArchive(module, text);
    for (const change of [{ fov: NaN }, { fov: "1" }, { extra: 1 }, { position: null }, { type: "ChAsset" }, { fov: undefined }])
        await assert.rejects(writeAssetArchive(module, { ...camera, ...change }));
    const longest = text + " ".repeat((2 << 20) - text.length);
    assert.deepEqual(await readAssetArchive(module, longest), camera);
    await assert.rejects(readAssetArchive(module, `${longest} `));
    // The memory of one call that holds as many numbers as a text of this size can.
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const glyphs = await defaultAsset(module, "ChGlyphs");
    const heat = { type: "ChPropertyScalar", name: "heat", min: 0, max: 1, data: [] };
    glyphs.points = Array.from({ length: 95000 }, () => ({ x: 0, y: 0, z: 0 }));
    heat.data = Array(95000).fill(1);
    glyphs.m_properties = [heat];
    const large = await writeAssetArchive(module, glyphs);
    assert.ok(large.length > 1.9 * 2 ** 20 && large.length <= 2 << 20, `${large.length}`);
    const bytes = new TextEncoder().encode(large);
    const offset = wasm.input_buffer(bytes.length) >>> 0;
    new Uint8Array(wasm.memory.buffer, offset, bytes.length).set(bytes);
    assert.equal(wasm.asset_archive_read(false), bytes.length);
    assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20, `${wasm.memory.buffer.byteLength}`);
    console.log(`longest archive: ${(wasm.memory.buffer.byteLength / 2 ** 20).toFixed(1)} MiB`);
}
console.log(`assets_archive: ${cases.length} archives and ${feaGlyphTypes.length} symbol types equal to C++`);
