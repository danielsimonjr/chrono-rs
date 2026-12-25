// Replay models-tire-visual.csv and models-tire-plots.csv through WebAssembly: tireVisualization on the descriptions
// of the Generic and FEDA tire and wheel classes, and tirePlots. The native replay is models_tire_visual.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels, wheelRimCollision } from "../web/chrono.mjs";
import { replay } from "./common/tire_shapes.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const CLASSES = ["Generic_FialaTire", "Generic_Pac02Tire", "Generic_Pac89Tire", "Generic_TMeasyTire",
    "Generic_TMsimpleTire", "FEDA_Pac02Tire", "FEDA_TMeasyTire", "FEDA_TMsimpleTire"];
const models = await createVehicleModels(module);
const { count, largest } = await replay(module, await read("models-tire-visual.csv"), i => {
    const tire = models.json(CLASSES[i]), file = JSON.parse(tire)["TIR Specification File"];
    return { tire, wheel: models.json(`${CLASSES[i].split("_")[0]}_Wheel`), tir: file && models.tir(file) };
});
assert.equal(count, 104);

const lines = (await read("models-tire-plots.csv")).trimEnd().split("\n").map(l => [Number(l[0]), l.slice(2)]);
for (const [i, name] of CLASSES.entries()) {
    const [path, ...script] = lines.filter(l => l[0] === i).map(l => l[1]);
    const options = { directory: "plots", part: "Tire" };
    if (path === undefined) {
        assert.throws(() => models.tirePlots(name, options), RangeError);
        continue;
    }
    const compiled = models.tirePlots(name, { ...options, compiledQuirks: true });
    assert.deepEqual(compiled, { path, script: script.map(l => `${l}\n`).join("") }, name);
    const plot = models.tirePlots(name, options);
    assert.equal(plot.path.replace("/", ""), path.replace("/", ""));
    assert.ok(plot.path.startsWith("plots/") && plot.script.includes("$ForceY"));
    assert.equal(plot.script.split("'").length % 2, 1, name);
}
for (const bad of [{ part: "a\0b" }, { directory: "d".repeat(1025) }, { compiledQuirks: 1 }])
    assert.throws(() => models.tirePlots("Generic_TMeasyTire", bad), RangeError);
assert.throws(() => models.tirePlots("Generic_Wheel"), RangeError);
const wheel = models.json("Generic_Wheel");
let rims = 0;
for (const line of (await read("models-rim-shape.csv")).trim().split("\n")) {
    const [index, right, offset, ...expected] = line.split(",").map(Number);
    if (index === 1) continue; // FEDA_Wheel adds no shape.
    const options = { side: right ? "right" : "left", offset };
    const flat = r => [r.radius, r.height, ...r.position, ...r.rotation];
    const ours = flat(await wheelRimCollision(module, wheel, { ...options, compiledQuirks: true }));
    assert.equal(ours.length, expected.length);
    ours.forEach((v, k) => assert.ok(Math.abs(v - expected[k]) <= 1e-16, line));
    const { position } = await wheelRimCollision(module, wheel, options);
    assert.deepEqual(position, [ours[2], ours[4], ours[3]]);
    rims++;
}
assert.equal(rims, 6);
await assert.rejects(wheelRimCollision(module, wheel, { offset: NaN }));
await assert.rejects(wheelRimCollision(module, wheel, { side: "middle" }));
await assert.rejects(wheelRimCollision(module, "{}"));
// Raw exports: the largest input, one byte more and the largest buffer.
const raw = (await WebAssembly.instantiate(module, {})).exports;
const fill = (text, size) => {
    const pointer = raw.input_buffer(size);
    assert.ok(pointer > 0);
    new Uint8Array(raw.memory.buffer, pointer, size).fill(32).set(new TextEncoder().encode(text));
};
for (const [size, expected] of [[2 ** 20, 9], [2 ** 20 + 1, 0], [2 ** 26, 0]]) {
    fill(wheel, size);
    assert.equal(raw.wheel_rim_collision(0, 0.1, 0), expected, `${size}`);
}
fill(wheel, wheel.length);
assert.equal(raw.wheel_rim_collision(2, 0.1, 0), 0);
assert.equal(raw.wheel_rim_collision(0, NaN, 0), 0);
for (const [directory, part, size] of [[1024, 1024, 0], [1025, 1024, 0], [1024, 1025, 0], [1, 1, 2 ** 26]]) {
    const text = ["Generic_TMeasyTire", "d".repeat(directory), "p".repeat(part)].join("\0");
    fill(text, Math.max(size, text.length));
    assert.equal(raw.vehicle_model_tire_plots(0) > 0, directory === 1024 && part === 1024, `${directory} ${part}`);
}
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
console.log(`${count} records, largest error ${largest.toExponential(1)}, 4 plot files, ${bytes} bytes`);
