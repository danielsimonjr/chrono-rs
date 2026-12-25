// Replay ChMeshFileLoader::ANCFShellFromGMFFile and BSTShellFromObjFile, and ChMeshExporter::WriteMesh and
// WriteFrame, against src/tests/rust/fea-mesh-files.sh through WebAssembly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellBst, parseAncfShellMesh, writeFeaFrame, writeFeaMesh } from "../web/chrono.mjs";

const wasm = await readFile(process.argv[2]);
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("fea-mesh-files.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const texts = Object.fromEntries((await read("fea-mesh-files.txt")).split("=== ").slice(1)
    .map(t => [t.slice(0, t.indexOf("\n")), t.slice(t.indexOf("\n") + 1)]));
const of = (kind, file) => rows.filter(r => r[0] === kind && r[1] === file).map(r => r.slice(3));
const placement = file => {
    const r = rows.find(r => r[0] === 0 && r[1] === file);
    return { scale: r[2], position: r.slice(3, 6), rotation: [0, 1, 2].map(i => r.slice(6 + 3 * i, 9 + 3 * i)) };
};
const largest = values => values.reduce((m, x) => Math.max(m, Math.abs(x)), 0);
const near = (got, want, scale) => {
    assert.equal(got.length, want.length);
    return largest(got.map((x, i) => (x - want[i]) / scale));
};

// Relative to the size of the values.
const GEOMETRY = 4e-15, FORCES = 6e-15;
// Both codes take forward differences of the forces.
const MATRIX = 1e-6;

let shells = 0;
const sources = [await read("../../data/fea/Plate.mesh"), await read("../../data/fea/Torus.mesh"), texts["skew.mesh"]];
for (const [file, source] of sources.entries()) {
    const mesh = await parseAncfShellMesh(wasm, source, { ...placement(file), compiledQuirks: true });
    const nodes = of(1, file), elements = of(2, file);
    assert.deepEqual([mesh.nodes.length, mesh.elements.length], [nodes.length, elements.length]);
    const size = largest(nodes.flatMap(r => r.slice(0, 3))), area = largest(nodes.map(r => r[6]));
    nodes.forEach((r, i) => {
        const n = mesh.nodes[i];
        shells = Math.max(shells, near(n.position, r.slice(0, 3), size), near(n.director, r.slice(3, 6), 1),
            near([n.averageArea], [r[6]], area));
        assert.equal(n.boundary, r[7] === 1);
    });
    elements.forEach((r, i) => {
        assert.deepEqual(mesh.elements[i].nodes, r.slice(0, 4));
        shells = Math.max(shells, near(mesh.elements[i].dimensions, r.slice(4, 6), r[4]));
    });
}
assert(shells <= GEOMETRY, `${shells}`);

const quad = "MeshVersionFormatted 2 Dimension 3 Vertices 4 0 0 0 1 4 0 0 1 3 2 0 1 0 1 0 1 Quadrilaterals 1 1 2 3 4 1 End";
const areas = async options => (await parseAncfShellMesh(wasm, quad, options)).nodes.map(n => n.averageArea);
assert.deepEqual(await areas(), [1, 2, 1.75, 0.75]);
assert.deepEqual(await areas({ compiledQuirks: true }), [1, 2, 0.75, 1.75]);
assert.deepEqual(await areas({ scale: 2 }), [4, 8, 7, 3]);
const skew = texts["skew.mesh"];
await assert.rejects(parseAncfShellMesh(wasm, skew.replace("5 6 9 8 7", "5 6 4 8 7")), /no quadrilateral with an area/);
await assert.rejects(parseAncfShellMesh(wasm, skew.replace("4 5 8 7 7", "4 5 8 10 7")));
for (const bad of [{ scale: NaN }, { scale: 0 }, { scale: 1e308 }, { position: [0, 0] }, { position: [0, NaN, 0] },
    { rotation: [[1, 0, 0], [0, 1, 0]] }, { compiledQuirks: 1 }])
    await assert.rejects(parseAncfShellMesh(wasm, skew, bad), undefined, JSON.stringify(bad));

const bst = await createShellBst(wasm);
const material = bst.material("isotropic", [1e7, 0.3], 1000);
const options = { material, thickness: 0.02 };
let points = 0, forces = 0, matrices = 0, residual = 0;
// Nodes and elements of the store before the import move the handles, not the result.
bst.node([9, 9, 9]);
bst.element();
for (const [k, name] of ["cube.obj", "tetrahedron.obj", "edge.obj", "open.obj"].entries()) {
    const file = 3 + k;
    const { position, rotation } = placement(file);
    const mesh = bst.fromObj(texts[name], { ...options, position, rotation });
    const elements = of(4, file);
    points = Math.max(points, ...of(3, file).map((r, i) => near(mesh.nodes[i].pos(), r, 1)));
    assert.deepEqual([mesh.nodes.length, mesh.elements.length], [of(3, file).length, elements.length]);
    elements.forEach((r, i) => {
        const c = mesh.connectivity[i];
        assert.deepEqual([...c.main, ...c.neighbours.map(n => n ?? -1)], r.slice(0, 6));
        assert.equal(mesh.elements[i].counts().numLayers, 1);
        mesh.elements[i].setupInitial();
    });
    mesh.nodes.forEach((n, i) => {
        const t = i + 1, p = n.pos();
        n.setPos([Math.sin(t), Math.cos(2 * t), Math.sin(3 * t)].map((d, j) => p[j] + 0.05 * d));
    });
    of(8, file).forEach((r, i) => {
        forces = Math.max(forces, near(mesh.elements[i].computeInternalForces().forces, r, largest(r)));
    });
    of(9, file).forEach((r, i) => {
        matrices = Math.max(matrices, near(mesh.elements[i].computeKRMmatricesGlobal(1, 0.1, 2).flat(), r, largest(r)));
    });
    mesh.nodes.forEach((n, i) => n.setOffsetVelLevel(3 * i));
    const [r] = of(10, file);
    let sum = new Array(r.length).fill(0);
    for (const e of mesh.elements) sum = e.eleIntLoadResidualF(sum, -0.5);
    residual = Math.max(residual, near(sum, r, largest(r)));
}
assert(points <= GEOMETRY, `${points}`);
assert(forces <= FORCES, `${forces}`);
assert(matrices <= MATRIX, `${matrices}`);
assert(residual <= FORCES, `${residual}`);
for (const [text, change] of [["v 0 0 0\n", {}], [texts["cube.obj"].replace("f 4 5 8", "f 4 5 9"), {}],
    [texts["cube.obj"], { thickness: 0 }], [texts["cube.obj"], { thickness: NaN }],
    [texts["cube.obj"], { position: [0, 0, NaN] }], [texts["cube.obj"], { rotation: [[1, 0, 0]] }],
    [texts["cube.obj"], { material: { handle: 7 } }], ["v 0 0 0\nv 1 0 0\nv 0 1 0\n" + "v 0 0 1\n".repeat(4096) + "f 1 2 3\n", {}]])
    assert.throws(() => bst.fromObj(text, { ...options, ...change }));
// A refused import adds nothing: the store still takes all the nodes that are left.
bst.clear();
const first = bst.material("isotropic", [1e7, 0.3], 1000);
const grid = n => {
    let text = "";
    for (let i = 0; i < n; i++) text += `v ${i} 0 0\nv ${i} 1 0\n`;
    for (let i = 1; i < n; i++) text += `f ${2 * i - 1} ${2 * i + 1} ${2 * i}\nf ${2 * i} ${2 * i + 1} ${2 * i + 2}\n`;
    return text;
};
assert.throws(() => bst.fromObj(grid(2049), { material: first, thickness: 0.02 }));
assert.equal(bst.fromObj(grid(2048), { material: first, thickness: 0.02 }).elements.length, 4094);
assert.throws(() => bst.fromObj(texts["tetrahedron.obj"], { material: first, thickness: 0.02 }));

const TYPES = ["cable", "shell", "brick", "other"];
for (const mesh of [0, 1]) {
    const cells = of(6, mesh).map(r => ({
        type: TYPES[r[0]], nodes: r.slice(1, 9).filter(n => n >= 0), deflection: r[9],
        strain: r[0] === 0 ? r.slice(10, 12) : r.slice(10),
    })).map(c => c.type === "other" ? { type: "other" } : c);
    const nodes = of(5, mesh).map(r => ({ position: r.slice(0, 3), velocity: r.slice(3, 6), acceleration: r.slice(6, 9) }));
    const quirks = await writeFeaMesh(wasm, cells, { compiledQuirks: true });
    assert.equal(quirks, texts[`cells${mesh}`]);
    assert.equal(await writeFeaFrame(wasm, { nodes, cells, meshText: quirks, compiledQuirks: true }), texts[`frame${mesh}`]);
    const plain = await writeFeaMesh(wasm, cells);
    const frame = await writeFeaFrame(wasm, { nodes, cells, meshText: plain });
    assert.equal(frame === texts[`frame${mesh}`], mesh === 1);
    if (mesh === 0) assert.match(frame, /CELLS 6 34\n[^]*CELL_TYPES 6\n[^]*CELL_DATA 6\nSCALARS Deflection float 1\nLOOKUP_TABLE default\n1e-20\n/);
    // The strain is not in the cells, only in a frame.
    assert.equal(await writeFeaMesh(wasm, cells.map(({ type, nodes }) => ({ type, nodes }))), plain);
    for (const bad of [{ nodes: nodes.slice(2) }, { meshText: "" }, { cells: [{ type: "cable", nodes: [0, 1] }] },
        { cells: [{ type: "cable", nodes: [0, 1], deflection: NaN, strain: [0, 0] }] },
        { cells: [{ type: "shell", nodes: [0, 1, 2], strain: [0, 0, 0] }] }, { compiledQuirks: 1 }])
        await assert.rejects(writeFeaFrame(wasm, { nodes, cells, meshText: plain, ...bad }));
}
assert.equal(await writeFeaMesh(wasm, []), "\nCELLS 0 0\n\nCELL_TYPES 0\n");
for (const bad of [[{ type: "wedge", nodes: [] }], [{ type: "brick", nodes: [0, 1, 2, 3, 4, 5, 6, -1] }],
    [{ type: "brick", nodes: [0, 1, 2, 3, 4, 5, 6, 0.5] }], new Array(100001).fill({ type: "other" })])
    await assert.rejects(writeFeaMesh(wasm, bad));

// The largest accepted inputs stay below 96 MiB of memory.
async function memory(run) {
    const { instantiate } = WebAssembly;
    let instance;
    WebAssembly.instantiate = async (...a) => {
        const result = await instantiate.apply(WebAssembly, a);
        instance = result.instance ?? result;
        return result;
    };
    try { await run(); } finally { WebAssembly.instantiate = instantiate; }
    return instance.exports.memory.buffer.byteLength / 2 ** 20;
}
const strip = n => {
    const line = [];
    line.push("MeshVersionFormatted 2 Dimension 3 Vertices", 2 * n);
    for (let i = 0; i < n; i++) line.push(`${i} 0 0 0 ${i} 1 0 0`);
    line.push("Quadrilaterals", n - 1);
    for (let i = 1; i < n; i++) line.push(`${2 * i - 1} ${2 * i + 1} ${2 * i + 2} ${2 * i} 0`);
    return line.join("\n") + "\nEnd\n";
};
const medit = await memory(async () => assert.equal((await parseAncfShellMesh(wasm, strip(50000))).nodes.length, 100000));
await assert.rejects(parseAncfShellMesh(wasm, strip(50001)), /too many/);
// The longest refused texts stay below it too: the counts are checked before the records, and the records of the other
// sections are not kept.
const plate = "MeshVersionFormatted 2 Dimension 3 Vertices 4\n0 0 0 0\n1 0 0 0\n1 1 0 0\n0 1 0 0\n";
const long = (head, record, name) => {
    const n = Math.floor((16 * 2 ** 20 - 200) / record.length);
    return `${head}${name} ${n}\n${record.repeat(n)}`;
};
const refusedMemory = [];
for (const [text, message] of [
    [long("MeshVersionFormatted 2 Dimension 3 ", "0 0 0 0\n", "Vertices"), /too many/],
    [long(plate, "1 2 3 4 0\n", "Quadrilaterals"), /too many/],
    [long(plate, "1 2 3 0\n", "Triangles"), /missing quadrilaterals/],
    [long(plate, "1 2 0\n", "Edges"), /missing quadrilaterals/],
    [long(plate, "1 2 3 4 0\n", "Tetrahedra"), /missing quadrilaterals/],
]) refusedMemory.push(await memory(() => assert.rejects(parseAncfShellMesh(wasm, text), message)));
console.log(`refused Medit texts: memory ${refusedMemory.join(", ")} MiB`);
assert.ok(Math.max(...refusedMemory) < 96);
const count = 100000;
const nodes = Array.from({ length: count }, (_, i) => ({ position: [i + 0.123456, -1.23456e-5, 1.23456e-5],
    velocity: [-1.23456e-5, -1.23456e-5, -1.23456e-5], acceleration: [-1.23456e-5, -1.23456e-5, -1.23456e-5] }));
const bricks = new Array(count).fill({ type: "brick", nodes: new Array(8).fill(count - 1) });
let meshText;
const write = await memory(async () => { meshText = await writeFeaMesh(wasm, bricks); });
const frame = await memory(() => writeFeaFrame(wasm, { nodes, cells: bricks, meshText }));
console.log(`shells ${shells}, BST points ${points}, forces ${forces}, matrices ${matrices}, residual ${residual}; memory ${medit}, ${write}, ${frame} MiB`);
assert.equal(meshText.length, 5400040);
await assert.rejects(writeFeaFrame(wasm, { nodes: [nodes[0]], cells: [], meshText: `${meshText} ` }));
assert(Math.max(medit, write, frame) < 96);
