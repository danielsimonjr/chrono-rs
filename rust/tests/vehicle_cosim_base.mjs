// The functions that every co-simulation node inherits from ChVehicleCosimBaseNode, with the bypass tire and the tire
// type readers, through createCosimNodeTools against vehicle-cosim-base.csv (src/tests/rust/vehicle-cosim-base.sh).
// Usage: node rust/tests/vehicle_cosim_base.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createCosimNodeTools } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const table = readFileSync(new URL("vehicle-cosim-base.csv", import.meta.url), "utf8").trimEnd().split("\n").map(l => l.split(","));
const rows = kind => {
    const some = table.filter(r => r[0] === kind);
    assert.ok(some.length > 0, `no ${kind} rows`);
    return some;
};
const tools = await createCosimNodeTools(wasm);
const refused = f => assert.throws(f, RangeError);

for (const [, code, name] of rows("T")) assert.equal(tools.nodeTypeName(Number(code)), name);
for (const bad of [-1, 4, 1.5]) refused(() => tools.nodeTypeName(bad));
const census = rows("C");
for (let k = 0; k < census.length; k += 5) {
    const run = census.slice(k, k + 5), types = run.map(r => Number(r[3]));
    for (const r of run) assert.equal(tools.isCosimNode(types, Number(r[2])), r[4] === "1", r.join());
}
refused(() => tools.isCosimNode([0, 2, 3], 3));
refused(() => tools.isCosimNode([0, 3, 2], 0));
// The largest list that is accepted, one rank above it, and the same through the raw export.
const crowd = n => [0, 2, ...new Array(n - 2).fill(3)];
assert.equal(tools.isCosimNode(crowd(65536), 0), true);
refused(() => tools.isCosimNode(crowd(65537), 0));

for (const r of rows("R")) {
    const [, world, tires, rank, ok, initialized, place, size] = r.map(Number);
    if (!ok) {
        refused(() => tools.terrainRanks(world, tires));
        refused(() => tools.frameworkInitialized(world, tires, rank));
        continue;
    }
    const ranks = tools.terrainRanks(world, tires);
    assert.equal(ranks.indexOf(rank), place);
    if (place >= 0) assert.equal(ranks.length, size);
    assert.equal(tools.frameworkInitialized(world, tires, rank, { compiledQuirks: true }), initialized === 1);
    assert.equal(tools.frameworkInitialized(world, tires, rank), true);
}
assert.equal(tools.terrainRanks(65536, 0).length, 65535);
refused(() => tools.terrainRanks(65537, 0));

for (const [, frame, digits, path] of rows("O")) {
    const args = ["out/dir", "vis", "dat", Number(frame), Number(digits)];
    assert.equal(tools.outputFilename(...args, { compiledQuirks: true }), path);
    const documented = Number(frame) < 0 ? `out/dir/vis_-${String(-Number(frame)).padStart(Number(digits) - 1, "0")}.dat` : path;
    assert.equal(tools.outputFilename(...args), documented);
}
refused(() => tools.outputFilename("a", "b", "c", 1, 65));
refused(() => tools.outputFilename("a\0", "b", "c", 1, 3));
for (const [, folder, suffix, node] of rows("D")) {
    assert.deepEqual(tools.outputFolders(folder, "probe", suffix), {
        node, simulation: `${node}/simulation`, visualization: `${node}/visualization`, images: `${node}/images`, results: `${node}/results.dat`,
    });
}
refused(() => tools.outputFolders("x".repeat(4097), "MBS"));

for (const [, x, n, w, text] of rows("P")) assert.equal(tools.progressBar(Number(x), Number(n), Number(w)).replace("\r", "|"), text);
for (const bad of [[1, 0], [8, 7], [1, 1, 4097]]) refused(() => tools.progressBar(...bad));

for (const id of ["0", "1", "2", "3", "4"]) {
    const run = rows("W").filter(r => r[1] === id);
    const rate = t => Number(t) > -100 ? Number(t) : undefined;
    const clock = tools.renderClock({ fps: rate(run[0][3]), saveImages: true });
    let frames = 0;
    run.forEach((r, i) => {
        if (i === run.length / 2 && rate(r[4]) !== undefined) clock.enable(rate(r[4]), true);
        const { render, saveImage } = clock.render(Number(r[5]));
        assert.equal(saveImage, render);
        frames += Number(render);
        assert.equal(frames, Number(r[6]), r.join());
    });
}
{
    // A refused rate or step leaves the clock as it was: the next frame comes at 0.1 s.
    const clock = tools.renderClock({ fps: 10 });
    assert.equal(clock.render(0).render, true);
    for (const bad of [NaN, Infinity]) refused(() => clock.enable(bad));
    for (const bad of [NaN, -1, Infinity]) refused(() => clock.render(bad));
    assert.deepEqual(clock.render(0.09), { render: false, saveImage: false });
    assert.deepEqual(clock.render(0.02), { render: true, saveImage: false });
}

for (const [, code, name] of rows("Y")) {
    assert.equal(tools.tireTypeName(Number(code), { compiledQuirks: true }), name);
    const documented = code === "2" ? "BYPASS" : name;
    assert.equal(tools.tireTypeName(Number(code)), documented);
    assert.equal(tools.tireTypeFromString(documented), Number(code));
}
refused(() => tools.tireTypeName(4));
for (const [, name, code] of rows("Z")) assert.equal(tools.tireTypeFromString(name, { compiledQuirks: true }), Number(code));
for (const [, file, code] of rows("S")) {
    assert.equal(tools.tireTypeFromSpec(readFileSync(new URL(`../../data/vehicle/${file}`, import.meta.url), "utf8")), Number(code), file);
}
refused(() => tools.tireTypeFromSpec(" ".repeat(65537)));

for (const r of rows("B")) {
    const [, index, mass, radius, width, kind, m, rad, w] = r.map(Number);
    const tire = tools.bypassTire(index, { mass, radius, width });
    assert.deepEqual([tire.rank, tire.interface, tire.mass, tire.radius, tire.width], [2 + index, ["BODY", "MESH"][kind], m, rad, w]);
    assert.deepEqual([tire.geometry.cylinders[0].radius, tire.geometry.cylinders[0].length], [radius, width]);
}
refused(() => tools.bypassTire(0, { mass: NaN, radius: 1, width: 1 }));

// RecvGeometry of the compiled messages, then SendGeometry of the result.
const messages = rows("G").map(([, , type, count, ...values]) => {
    const size = [4, 4, 8][type], bytes = new Uint8Array(5 + size * Number(count)), view = new DataView(bytes.buffer);
    bytes[4] = Number(type);
    values.forEach((v, i) => view[["setInt32", "setFloat32", "setFloat64"][type]](5 + size * i, Number(v), true));
    return bytes;
});
const geometry = tools.receiveGeometry(messages, 1);
const flat = g => [g.materials, g.boxes.map(b => [b.position, b.rotation, b.lengths, b.material]), g.spheres.map(s => [s.position, s.radius, s.material]),
    g.cylinders.map(c => [c.position, c.rotation, c.radius, c.length, c.material]),
    g.meshes.map(m => [m.vertices.length, m.normals.length, m.faces.length, m.material, m.vertices, m.normals, m.faces.map((f, i) => [f, m.faceNormals[i]])])].flat(Infinity);
assert.deepEqual(flat(geometry), rows("H")[0].slice(7).map(Number));
assert.deepEqual(tools.sendGeometry(geometry, 1, 1), messages);
refused(() => tools.receiveGeometry(messages.slice(0, -1), 1));
refused(() => tools.receiveGeometry([...messages, messages[1]], 1));
refused(() => tools.receiveGeometry([messages[1]], 1));
refused(() => tools.sendGeometry({ materials: [[1, 2]] }, 1, 1));
refused(() => tools.sendGeometry({ hulls: 0.5 }, 1, 1));

// The largest geometry list (2^20 numbers) and one row above it.
const big = extra => ({ meshes: [{ vertices: Array.from({ length: 349522 + extra }, (_, i) => [i, 0, 1]), normals: [], faces: [], faceNormals: [] }] });
const frames = tools.sendGeometry(big(0), 1, 1);
assert.equal(tools.receiveGeometry(frames, 1).meshes[0].vertices.length, 349522);
const bytes = tools.memoryBytes();
assert.ok(bytes < 96 << 20, `${bytes} bytes`);
refused(() => tools.sendGeometry(big(1), 1, 1));
console.log(`cosim base node: ${table.length} rows, ${(bytes / 2 ** 20).toFixed(1)} MiB after the largest geometry`);
