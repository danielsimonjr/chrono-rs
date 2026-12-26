// The readers of ChUtilsJSON.h and ChUtilsYAML.h through Wasm, against src/tests/rust/chrono-io-readers.sh, which describes
// the file. Tolerance, declared before the comparison: 1e-15 relative to max(1, |C++|); the largest error is printed.
// node rust/tests/chrono_io_readers.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createJsonReaders, createYamlDocument, createYamlFileHandler } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("chrono-io-readers.txt", import.meta.url), "utf8");
const cases = table.trimEnd().split("\n").map(line => {
    const [format, name, options, document, result] = line.split("\t");
    return { format, name, options: JSON.parse(options), document: document.replaceAll("\\n", "\n"), result: JSON.parse(result) };
});
assert.equal(cases.length, 210);

let largest = 0;
function compare(a, b, at) {
    if (typeof a === "number" && typeof b === "number") {
        const error = Math.abs(a - b) / Math.max(1, Math.abs(b));
        largest = Math.max(largest, error);
        assert.ok(error <= 1e-15, `${at}: ${a} ${b}`);
    } else if (a !== null && b !== null && typeof a === "object" && typeof b === "object") {
        assert.deepEqual(Object.keys(a), Object.keys(b), at);
        for (const key of Object.keys(b)) compare(a[key], b[key], `${at}.${key}`);
    } else assert.equal(a, b, at);
}

// C++ moves the vertices of a mesh and keeps no names: replace the pose by the images of four corners.
function asCpp(record) {
    if (!record?.coll_hulls) return record;
    const rotate = ([w, x, y, z], v) => {
        const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
        return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2], v[2] + w * t[2] + x * t[1] - y * t[0]];
    };
    const mesh = ({ filename, pos, rot, scale, ...rest }) => {
        assert.ok(filename.endsWith("/box.obj"));
        const corners = [[0, 0, 0], [scale, 0, 0], [0, scale, 0], [0, 0, scale]].map(v => rotate(rot, v).map((x, i) => x + pos[i]));
        return { corners, ...rest };
    };
    return { ...record, coll_hulls: record.coll_hulls.map(({ material }) => ({ material })),
        coll_meshes: record.coll_meshes.map(mesh), vis_meshes: record.vis_meshes.map(mesh) };
}

const json = await createJsonReaders(module);
const grid = (xs, law) => xs.flatMap(x => [-1, -0.3, 0, 0.6].map(v => law(x, v)));
const jsonCalls = {
    ReadFileJSON: t => json.readFileJson(t),
    ReadVectorJSON: t => json.readVector(t),
    ReadVector2JSON: t => json.readVector2(JSON.parse(t)),
    ReadQuaternionJSON: t => json.readQuaternion(t),
    ReadCoordinateSystemJSON: t => json.readCoordinateSystem(t),
    ReadFrameJSON: t => json.readFrame(JSON.parse(t)),
    ReadColorJSON: t => json.readColor(t),
    ReadMaterialInfoJSON: t => json.readMaterialInfo(t),
    ReadBushingDataJSON: t => json.readBushingData(t),
    ReadJointTypeJSON: (t, quirks) => json.readJointType(JSON.parse(t), quirks),
    ReadBodyGeometryJSON: t => json.readBodyGeometry(t, { dataPath: "data/" }),
    ReadTSDAGeometryJSON: t => json.readTsdaGeometry(t),
    ReadTSDAFunctorJSON(t) {
        if (t === "{}") return assert.throws(() => json.readTsdaFunctor(t)), null;
        const { freeLength, force } = json.readTsdaFunctor(t);
        return { free_length: freeLength, forces: grid([0.3, 0.35, 0.4, 0.5, 0.57, 0.6, 0.68], force) };
    },
    ReadRSDAFunctorJSON(t) {
        if (t === "{}") return assert.throws(() => json.readRsdaFunctor(t)), null;
        const { freeAngle, torque } = json.readRsdaFunctor(t);
        return { free_angle: freeAngle, torques: grid([0.3, 0.45, 0.5, 0.57, 0.68], torque) };
    },
    ChMapData(t, quirks) {
        const data = json.createMapData(quirks);
        for (const rows of JSON.parse(t)) data.read(rows);
        return { map: data.set([], 2, -0.5), pairs: data.setPairs(data.setPairs([[100, 200]], 0.1, 3)) };
    },
};

const files = ["model/./box.obj", "model/box.obj", "model/../data/box.obj", "data/box.obj"];
async function handler({ reference, relative, type }) {
    const h = await createYamlFileHandler(module);
    if (type) h.setType(type);
    if (reference === "missing") throw new Error("the page knows that the path does not exist");
    if (reference) h.setReferenceDirectory(reference, reference === "model" ? "directory" : "file");
    if (relative) h.setRelativePath(relative);
    return h;
}
function describe(h, file) {
    let filename = "error";
    try { filename = h.getFilename(file, { files }); } catch (e) { assert.match(e.message, /does not exist/); }
    return { type: h.getType(), reference: h.getReferenceDirectory(), relative: h.getRelativePath(), info: h.getInfo(), filename };
}
const direct = { ReadVector: "readVector", ReadVector2: "readVector2", ReadQuaternion: "readQuaternion", ReadContactMaterialData: "readContactMaterialData",
    ReadColor: "readColor", ReadColorMapType: "readColorMapType", ReadVisualizationType: "readVisualizationType", ReadSolverType: "readSolverType",
    ReadIntegratorType: "readIntegratorType", ReadCardanAngles: "readCardanAngles", ReadRotation: "readRotation",
    ReadCoordinateSystem: "readCoordinateSystem", ReadFunction: "readFunction" };
async function yamlCall({ name, options, document }, quirks) {
    if (name === "ChYamlFileHandler") return describe(await handler(options), options.file);
    if (name === "ChYamlFileHandler::Read") {
        const h = await handler(options);
        h.read(document);
        return describe(h, options.file);
    }
    const doc = await createYamlDocument(module, document);
    const useDegrees = options.degrees;
    if (name === "CheckVersion") return doc.checkVersion("v");
    if (name === "PrintNodeType") return ` ${doc.getNodeType("v")}`;
    if (name === "ReadCollisionGeometry") return doc.readCollisionGeometry("v", { useDegrees, fileHandler: await handler(options), files });
    if (name === "ReadBodyGeometry") {
        return doc.readBodyGeometry("v", { useDegrees, readVisualization: options.visualization, readCollision: options.collision,
            readContactMaterials: options.materials, fileHandler: await handler(options), files, ...quirks });
    }
    return doc[direct[name]]("v", useDegrees === undefined ? undefined : { useDegrees });
}
async function run(c, compiledQuirks) {
    try {
        return asCpp(c.format === "json" ? jsonCalls[c.name](c.document, { compiledQuirks }) : await yamlCall(c, { compiledQuirks }));
    } catch (e) {
        if (e instanceof assert.AssertionError) throw e;
        return "error";
    }
}
const isQuirk = c => c.name === "ReadJointTypeJSON" ? /Screw|lock/.test(c.document)
    : c.name === "ChMapData" ? c.document.includes("[[7, 8]") : c.name === "ReadBodyGeometry" && c.options.materials === false;
let quirks = 0;
for (const c of cases) {
    const at = `${c.name} ${c.document}`;
    compare(await run(c, true), c.result, at);
    if (isQuirk(c)) quirks++;
    else compare(await run(c, false), c.result, at);
}
assert.equal(quirks, 4);

// The documented behaviour of the three defects.
assert.throws(() => json.readJointType("Screw"));
assert.throws(() => json.readTsdaFunctor({ "Free Length": 0.5, "Spring Coefficient": 90, "Spring Curve Data": [[0, 0], [1, 5]] }));
const data = json.createMapData();
data.read([[0, 1], [2, 5], [1, -3]]);
data.read([[7, 8], [9, 10]]);
assert.deepEqual(data.setPairs([[100, 200]], 2, -1), [[100, 200], [14, -8], [18, -10]]);
const c = cases.find(c => c.name === "ReadBodyGeometry" && isQuirk(c));
const shapes = asCpp(await yamlCall(c, {}));
assert.deepEqual([shapes.materials.length, shapes.coll_boxes[0].material, shapes.coll_meshes.length, shapes.coll_hulls.length], [0, -1, 2, 1]);

// A refused call throws and changes nothing.
for (const bad of [[[1, 2, 3]], [[1]], 7, [[1, null]], [[1, "a"]]]) assert.throws(() => data.read(bad));
assert.deepEqual(data.set(), [[7, 8], [9, 10]]);
assert.throws(() => data.set([[9, 0]]));
assert.throws(() => data.set([], NaN));
assert.throws(() => data.setPairs([], 1e308, 1e308));
for (const call of [() => json.readVector([1, 2]), () => json.readVector(undefined), () => json.readVector([1, 2, NaN]), () => json.readFileJson("null"),
    () => json.readColor([0, 0, 1e39]), () => json.readJointType("Screw", { compiledQuirks: 1 }), () => json.readBodyGeometry({}, { dataPath: 3 }),
    () => json.readTsdaFunctor({ "Free Length": 1, "Spring Coefficient": 1 }).force(NaN, 0)]) assert.throws(call);
const h = await handler({ reference: "a/b.yaml", relative: "x" });
for (const call of [() => h.setType("X"), () => h.setReferenceDirectory(""), () => h.setReferenceDirectory("a", "link"), () => h.setRelativePath(3),
    () => h.read("data_path:\n  root: y\n"), () => h.read(3)]) assert.throws(call);
assert.deepEqual([h.getType(), h.getReferenceDirectory(), h.getRelativePath()], ["REL", "a", "x"]);
assert.equal(h.getFilename("m.obj"), "a/x/m.obj");
await assert.rejects(createYamlDocument(module, "- 1"));
await assert.rejects(createYamlDocument(module, ""));
const doc = await createYamlDocument(module, "a:\n  - [1, .inf, 0]\n");
assert.throws(() => doc.readVector("a.0"), /a\.0: a number is not finite/);
assert.throws(() => doc.readVector("a.1"), /no node/);
assert.throws(() => doc.readRotation("a.0", { useDegrees: 1 }), /invalid options/);

// The raw export refuses a size outside the buffer and options that are no text.
const { exports: wasm } = await WebAssembly.instantiate(module);
wasm.input_buffer(4);
assert.equal(wasm.chrono_io_read(5, true), 0);
assert.equal(wasm.chrono_io_read(0, false), 0);

// The largest documents and one byte more: 2^20 bytes.
const size = 1 << 20;
async function memory(yaml, text) {
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const head = new TextEncoder().encode(`{"function":"${yaml ? "PrintNodeType" : "ReadFileJSON"}"}`);
    const offset = wasm.input_buffer(head.length + text.length) >>> 0;
    const bytes = new Uint8Array(wasm.memory.buffer, offset, head.length + text.length);
    bytes.set(head);
    bytes.set(new TextEncoder().encode(text), head.length);
    const n = wasm.chrono_io_read(head.length, yaml) >>> 0;
    const record = JSON.parse(new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n)));
    return { record, mebibytes: wasm.memory.buffer.byteLength / 2 ** 20 };
}
const zeros = `[${"0,".repeat(size / 2 - 2)}0] `;
const row = "- [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]\n";
const rows = `a:\n${row.repeat(16000)}`;
const flow = `a: [${"0,".repeat(size / 2 - 4)}0] `.padEnd(size);
for (const [yaml, text] of [[false, zeros], [true, rows], [true, flow]]) {
    assert.ok(text.length <= size);
    const { record, mebibytes } = await memory(yaml, text);
    assert.ok("value" in record, record.error);
    assert.ok(mebibytes < 96, `${mebibytes} MiB`);
    console.log(`${yaml ? "YAML" : "JSON"} text of ${text.length} bytes: ${mebibytes.toFixed(1)} MiB`);
}
assert.equal(zeros.length, size);
assert.equal(flow.length, size);
assert.ok("error" in (await memory(false, `${zeros} `)).record);
assert.ok("error" in (await memory(true, `${flow} `)).record);
// Options of 2^20 bytes and one byte more.
for (const extra of [0, 1]) {
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const bytes = new TextEncoder().encode(`${'{"function":"ReadFileJSON"}'.padEnd(size + extra)}[1]`);
    const offset = wasm.input_buffer(bytes.length) >>> 0;
    new Uint8Array(wasm.memory.buffer, offset, bytes.length).set(bytes);
    assert.equal(wasm.chrono_io_read(size + extra, false) > 0, extra === 0);
}
assert.equal(json.readFileJson(zeros).length, size / 2 - 1);
assert.throws(() => json.readFileJson(`${zeros} `));
console.log(`chrono_io_readers: 210 documents, largest relative error ${largest.toExponential(2)}`);
