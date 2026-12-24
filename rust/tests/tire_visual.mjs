// The spindle visualization assets of the JSON wheel and the JSON force-element tires through
// Wasm (tireVisualization) against the same compiled table as rust/tests/tire_visual.rs
// (tire-visual.csv), with the same declared tolerance: 1e-15 absolute on every number; counts,
// kinds, parts and file names exact. Rejected calls throw and keep the module usable.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tireVisualization } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}`, import.meta.url), "utf8");
const TIRES = await Promise.all(["TMeasyTire", "FialaTire", "Pac89Tire", "Pac02Tire", "TMsimpleTire", "RigidTire",
    "RigidMeshTire_Coarse"]
    .map(name => read(`tire/HMMWV_${name}.json`)));
const TIR = await read("tire/HMMWV_Pac02Tire.tir");
const WHEEL = await read("wheel/HMMWV_Wheel.json");
const TOLERANCE = 1e-15;
// The files hold comments.
const plain = text => text.replace(/\/\/[^\n]*/g, "").replace(/\/\*[^]*?\*\//g, "");
const rows = (await readFile(new URL("tire-visual.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
let largest = 0;
const close = (actual, expected, what) => {
    const error = Math.abs(actual - expected);
    assert.ok(error <= TOLERANCE, `${what}: ${actual} vs ${expected}`);
    largest = Math.max(largest, error);
};
const options = (i, extra) => ({ ...(i === 3 ? { tir: TIR } : {}), ...extra });
let count = 0;
for (const row of rows) {
    const i = row[1];
    if (row[0] === 0) {
        const r = await tireVisualization(module, WHEEL, TIRES[i], options(i, { wheel: "none", tire: "none" }));
        close(r.visualizationWidth, row[2], "GetVisualizationWidth");
        close(r.radius, row[3], "GetRadius");
        assert.equal(r.shapes.length, 0);
        count++;
        continue;
    }
    const side = row[3] === 0 ? "left" : "right";
    const vis = ["none", "primitives", "mesh", "collision"][row[4]];
    const r = await tireVisualization(module, WHEEL, TIRES[i],
        options(i, { side, offset: row[2], wheel: vis, tire: vis }));
    assert.equal(r.side, side, "ChWheel::GetSide");
    const { "Visualization": { "Mesh Filename Left": l, "Mesh Filename Right": m } = {} } = JSON.parse(plain(TIRES[i]));
    assert.equal(r.tireMeshFile, row[5] < 0 ? null : [l, m][row[5]], "tire GetMeshFilename");
    assert.equal(r.wheelMeshFile, row[6] === 0 ? "hmmwv/hmmwv_rim.obj" : null, "wheel GetMeshFilename");
    assert.equal(r.shapes.length, row[7]);
    r.shapes.forEach((s, k) => {
        const c = row.slice(8 + 10 * k, 18 + 10 * k);
        assert.equal(s.part, k === 0 ? "wheel" : "tire");
        assert.equal(s.kind, c[0] === 0 ? "cylinder" : "mesh");
        if (s.kind === "mesh") assert.equal(s.file, k === 0 ? "hmmwv/hmmwv_rim.obj" :
            vis === "mesh" ? [l, m][row[3]] : JSON.parse(plain(TIRES[i]))["Contact Mesh"]["Mesh Filename"]);
        [...s.position, ...s.rotation, s.radius, s.height].forEach((x, j) => close(x, c[1 + j], `shape ${k} ${j}`));
    });
    const removed = await tireVisualization(module, WHEEL, TIRES[i],
        options(i, { side, offset: row[2], wheel: vis, tire: vis, remove: ["wheel", "tire"] }));
    assert.equal(removed.shapes.length, row[8 + 10 * row[7]]);
    count++;
}
assert.equal(count, 91);
// The parts are removed separately.
{
    const r = await tireVisualization(module, WHEEL, TIRES[0], { side: "right", offset: 0.1, wheel: "collision",
        tire: "mesh", remove: ["wheel"] });
    assert.equal(r.offset, -0.1);
    assert.deepEqual(r.shapes.map(s => [s.part, s.kind, s.file]), [["tire", "mesh", "hmmwv/hmmwv_tire_right.obj"]]);
    const t = await tireVisualization(module, WHEEL, TIRES[0], { wheel: "collision", tire: "mesh", remove: ["tire"] });
    assert.deepEqual(t.shapes.map(s => [s.part, s.kind]), [["wheel", "cylinder"]]);
    assert.equal(t.tireMeshFile, "hmmwv/hmmwv_tire_left.obj", "the name stays as in C++");
}
// Rejections.
for (const args of [
    [WHEEL, TIRES[3], {}],
    [TIRES[0], TIRES[0], {}],
    [WHEEL, WHEEL, {}],
    [WHEEL, TIRES[0], { side: "middle" }],
    [WHEEL, TIRES[0], { offset: NaN }],
    [WHEEL, TIRES[0], { wheel: "model" }],
    [WHEEL, TIRES[0], { remove: ["rim"] }],
    [WHEEL, TIRES[1].replace("\"Width\": 0.318\n", "\"Width\": \"wide\"\n"), {}],
    [WHEEL.replace("hmmwv/hmmwv_rim.obj", "m".repeat(4097)), TIRES[0], {}],
    ["", TIRES[0], {}],
]) {
    await assert.rejects(tireVisualization(module, ...args), RangeError);
}
// Raw export: rejected codes report 0, and one call keeps the memory bounded.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    for (const call of [[2, 0, 1, 1, 0], [0, NaN, 1, 1, 0], [0, 0, 4, 1, 0], [0, 0, 1, 4, 0], [0, 0, 1, 1, 4], [0, 0, 1, 1, 0]])
        assert.equal(raw.tire_visual(...call), 0);
    assert.ok(raw.memory.buffer.byteLength <= 96 * 2 ** 20);
}
console.log(`tire visual: ${count} records, largest error ${largest.toExponential(1)}`);
