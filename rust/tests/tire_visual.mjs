// The spindle visualization assets of the JSON wheel and the JSON force-element tires through
// Wasm (tireVisualization) against the same compiled table as rust/tests/tire_visual.rs
// (tire-visual.csv), with the same declared tolerance: 1e-15 absolute on every number; counts,
// kinds, parts and file names exact. Rejected calls throw and keep the module usable.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tireVisualization } from "../web/chrono.mjs";
import { replay } from "./common/tire_shapes.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/hmmwv/${file}`, import.meta.url), "utf8");
const TIRES = await Promise.all(["TMeasyTire", "FialaTire", "Pac89Tire", "Pac02Tire", "TMsimpleTire", "RigidTire",
    "RigidMeshTire_Coarse"]
    .map(name => read(`tire/HMMWV_${name}.json`)));
const TIR = await read("tire/HMMWV_Pac02Tire.tir");
const WHEEL = await read("wheel/HMMWV_Wheel.json");
const { count, largest } = await replay(module, await readFile(new URL("tire-visual.csv", import.meta.url), "utf8"),
    i => ({ tire: TIRES[i], wheel: WHEEL, ...(i === 3 ? { tir: TIR } : {}) }));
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
