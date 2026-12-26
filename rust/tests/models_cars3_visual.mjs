// The visualization assets and the characteristic plots of the tire classes of the HMMWV, Sedan, BMW E90, ARTcar,
// G500, Gator, Cherokee and CityBus models and of the two ARTcar wheels through Wasm, against the same two files as
// rust/tests/models_cars3_visual.rs (models-cars3-visual.csv, models-cars3-plots.txt), with the same declared
// tolerances: sizes exact, frames 1e-15, plotted forces 5.0001e-6 relative (six digits); the plot texts are equal.
// Generator: src/tests/rust/models-cars3-visual.sh, which also gives the order of the classes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels, tireVisualization, wheelRimCollision } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const FRAME = 1e-15, SCRIPT = 5.0001e-6;
const CLASSES = ["HMMWV_TMeasyTire", "HMMWV_TMsimpleTire", "HMMWV_FialaTire", "HMMWV_Pac89Tire", "HMMWV_Pac02Tire",
    "Sedan_TMeasyTire", "Sedan_TMsimpleTire", "Sedan_Pac02Tire", "BMW_E90_TMeasyTireFront", "BMW_E90_TMeasyTireRear",
    "BMW_E90_TMsimpleTireFront", "BMW_E90_TMsimpleTireRear", "ARTcar_TMeasyTire", "ARTcar_RigidTire",
    "G500_TMeasyTireFront", "G500_TMeasyTireRear", "Gator_TMeasyTire_Front", "Gator_TMeasyTire_Rear",
    "Cherokee_TMeasyTire", "CityBus_TMeasyTire", "CityBus_Pac02Tire", "MAN_TMeasyTire",
    "MAN_TMsimpleTire"];
const WHEELS = ["ARTcar_WheelLeft", "ARTcar_WheelRight"];
const KINDS = ["none", "primitives", "mesh", "collision"];
const models = await createVehicleModels(module);
const rows = (await read("models-cars3-visual.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const tires = CLASSES.map(name => {
    const text = models.json(name), file = JSON.parse(text)["TIR Specification File"];
    return { text, tir: file === undefined ? {} : { tir: models.tir(file) } };
});
const curves = new Map();
const seen = [0, 0, 0, 0, 0];
let frame = 0, force = 0;
const compare = (shapes, row, label) => {
    assert.equal(shapes.length, row[0], label);
    if (shapes.length === 0) return;
    const [s] = shapes;
    assert.deepEqual([s.kind, s.radius, s.height], [row[1] === 0 ? "cylinder" : "mesh", row[9], row[10]], label);
    [...s.position, ...s.rotation].forEach((v, i) => {
        const error = Math.abs(v - row[2 + i]);
        assert.ok(error <= FRAME, `${label}: ${v} against ${row[2 + i]}`);
        frame = Math.max(frame, error);
    });
};
for (const row of rows) {
    const [kind, index] = row, options = { offset: row[2], side: row[3] === 0 ? "left" : "right" };
    seen[kind]++;
    if (kind === 0) {
        const r = await tireVisualization(module, models.json(WHEELS[0]), tires[index].text,
            { ...tires[index].tir, wheel: "none", tire: "none" });
        assert.deepEqual([r.visualizationWidth, r.radius], [row[2], row[3]], CLASSES[index]);
    } else if (kind === 1) {
        const { text, tir } = tires[index], label = `${CLASSES[index]} ${row.slice(2, 5)}`;
        const all = { ...tir, ...options, wheel: "none", tire: KINDS[row[4]] };
        const r = await tireVisualization(module, models.json(WHEELS[0]), text, all);
        const vis = JSON.parse(text).Visualization;
        assert.equal(r.tireMeshFile, row[5] < 0 ? null :
            [vis["Mesh Filename Left"], vis["Mesh Filename Right"]][row[5]], label);
        compare(r.shapes, row.slice(6, 17), label);
        const removed = await tireVisualization(module, models.json(WHEELS[0]), text, { ...all, remove: ["tire"] });
        assert.equal(removed.shapes.length, row[17], label);
    } else if (kind === 2) {
        const label = `${WHEELS[index]} ${row.slice(2, 5)}`, all = { ...options, wheel: KINDS[row[4]], tire: "none" };
        const r = await tireVisualization(module, models.json(WHEELS[index]), tires[0].text, all);
        const side = index === 0 ? "L" : "R";
        assert.deepEqual([r.wheelMeshFile, r.wheelMeshName], [`artcar/wheel_${side}.obj`, `wheel_${side}_POV_geom`]);
        assert.equal(r.shapes.some(s => s.kind === "mesh") ? 0 : -1, row[5], label);
        compare(r.shapes, row.slice(6, 17), label);
        const removed = await tireVisualization(module, models.json(WHEELS[index]), tires[0].text,
            { ...all, remove: ["wheel"] });
        assert.equal(removed.shapes.length, row[17], label);
    } else if (kind === 4) {
        const wheel = models.json(["HMMWV_Wheel", "Cherokee_Wheel"][index]);
        const r = await wheelRimCollision(module, wheel, { ...options, compiledQuirks: true });
        const ours = [r.radius, r.height, ...r.position, ...r.rotation];
        assert.equal(ours.length, row.length - 4);
        ours.forEach((v, i) => assert.ok(Math.abs(v - row[4 + i]) <= FRAME, `rim ${row}`));
        // The compiled classes put the offset on the Z axis of the spindle; the wheel axis is Y.
        const { position } = await wheelRimCollision(module, wheel, options);
        assert.deepEqual(position, [r.position[0], r.position[2], r.position[1]]);
    } else {
        if (!curves.has(index))
            curves.set(index, models.tirePlots(CLASSES[index]).script.split("\n")
                .map(l => l.split("\t").map(Number)).filter(v => v.length === 3));
        const [slip, one, two] = curves.get(index)[101 * row[2] + Math.round(100 * row[3])];
        assert.ok(Math.abs(slip - row[3]) < 1e-12);
        [[one, row[4]], [two, row[5]]].forEach(([a, b]) => {
            const error = Math.abs(a - b) / Math.max(1, Math.abs(b));
            assert.ok(error <= SCRIPT, `${CLASSES[index]} slip ${slip}: ${a} against ${b}`);
            force = Math.max(force, error);
        });
    }
}
assert.deepEqual(seen, [23, 368, 32, 504, 12]);

assert.deepEqual([...CLASSES, ...WHEELS].map(name => {
    const vis = JSON.parse(models.json(name)).Visualization;
    const files = WHEELS.includes(name) ? [vis["Mesh Filename"], vis["Mesh Name"]] :
        [vis["Mesh Filename Left"], vis["Mesh Filename Right"]];
    return [name, ...files].join(" ");
}), (await read("models-cars3-meshes.txt")).trim().split("\n"));

const plots = (await read("models-cars3-plots.txt")).split("== ").slice(1);
assert.equal(plots.length, 17);
const at = { directory: "DIR", part: "NAME" };
for (const part of plots) {
    const [name, path] = part.split("\n", 2), script = part.slice(name.length + path.length + 2);
    assert.deepEqual(models.tirePlots(name, { ...at, compiledQuirks: true }), { path, script });
    const plot = models.tirePlots(name, at);
    assert.ok(plot.path.startsWith("DIR/") && plot.script.split("\n").every(l => l.split("'").length % 2 === 1), name);
}

// Rejections keep the models usable; the limit of a name is 1024 bytes, which a wide character reaches earlier.
const long = "d".repeat(1024);
assert.ok(models.tirePlots("Sedan_TMeasyTire", { directory: long, part: long }).path.length > 2048);
for (const [name, directory, options] of [
    ["Sedan_Pac02Tire", "a"], ["ARTcar_WheelLeft", "a"], ["Sedan", "a"], ["", "a"], [7, "a"],
    ["Sedan_TMeasyTire", `${long}d`], ["Sedan_TMeasyTire", "é".repeat(513)], ["Sedan_TMeasyTire", "a\0b"],
    ["Sedan_TMeasyTire", "a", { part: `${long}d` }], ["Sedan_TMeasyTire", "a", { compiledQuirks: 1 }],
])
    assert.throws(() => models.tirePlots(name, { directory, ...options }), RangeError, `${name}`);
await assert.rejects(tireVisualization(module, models.json(WHEELS[0])
    .replace('"Mesh In Spindle Axes":1', '"Mesh In Spindle Axes":2'), tires[0].text), RangeError);
// The raw export refuses a missing or an additional field and keeps INPUT.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const write = text => {
        const bytes = new TextEncoder().encode(text);
        const at = raw.input_buffer(bytes.length);
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    };
    for (const text of ["", "Sedan_TMeasyTire", "Sedan_TMeasyTire\0a", "Sedan_TMeasyTire\0a\0b\0c"]) {
        write(text);
        assert.equal(raw.vehicle_model_tire_plots(0), -1);
    }
    write(`Sedan_TMeasyTire\0${long}\0${long}`);
    assert.ok(raw.vehicle_model_tire_plots(0) > 2048);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20);
}
console.log(`cars3 visual: 423 asset records, largest frame error ${frame.toExponential(1)}; ` +
    `504 forces, largest relative error ${force.toExponential(1)}; ${plots.length} plot files equal`);
