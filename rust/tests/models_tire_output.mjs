// The visualization and plot output of the tire classes of the Duro, Kraz, MTV, Unimog, UAZBUS and mrole models
// through Wasm (createVehicleModels meshTireJson and tirePlots, tireVisualization) against the same tables as
// rust/tests/models_tire_output.rs, with the same declared tolerances: 1e-15 absolute on every number of the shapes,
// counts and kinds exact, plot numbers to one unit of their sixth digit. Generator: src/tests/rust/models-tire-output.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels, tireVisualization } from "../web/chrono.mjs";

const TOLERANCE = 1e-15;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const models = await createVehicleModels(module);
const TIRES = ["Duro_RigidTire", "Duro_TMeasyTire", "Duro_TMsimpleTire", "Kraz_tractor_Tire", "Kraz_trailer_Tire",
    "FMTV_RigidTire", "FMTV_TMeasyTire", "U401_RigidTire", "U401_FialaTire", "U401_TMeasyTire", "U401_TMsimpleTire",
    "UAZBUS_RigidTire", "UAZBUS_TMeasyTireFront", "UAZBUS_TMeasyTireRear", "UAZBUS_Pac02Tire", "mrole_RigidTire",
    "mrole_TMeasyTire", "mrole_TMeasyTireSoil", "mrole_TMeasyTireSand"];
const wheel = models.json("Duro_Wheel");
let largest = 0;
function close(actual, expected, what) {
    const error = Math.abs(actual - expected);
    assert.ok(error <= TOLERANCE, `${what}: ${actual} vs ${expected}`);
    largest = Math.max(largest, error);
}
const count = [0, 0];
for (const line of (await text("models-tire-output.csv")).trim().split("\n")) {
    const row = line.split(",").map(Number);
    const name = TIRES[row[1]];
    count[row[0]]++;
    const json = row[0] === 1 && row[2] === 1 ? models.meshTireJson(name) : models.json(name);
    const tir = name === "UAZBUS_Pac02Tire" ? { tir: models.tir("uaz/tire/UAZBUS_Pac02Tire.tir") } : {};
    if (row[0] === 0) {
        const r = await tireVisualization(module, wheel, json, { ...tir, wheel: "none", tire: "none" });
        close(r.visualizationWidth, row[2], name);
        close(r.radius, row[3], name);
        continue;
    }
    const vis = ["none", "primitives", "mesh", "collision"][row[5]];
    const options = { ...tir, offset: row[3], side: ["left", "right"][row[4]], wheel: "none", tire: vis };
    const r = await tireVisualization(module, wheel, json, options);
    assert.equal(r.tireMeshFile !== null, row[6] === 1, line);
    assert.equal(r.shapes.length, row[7], line);
    r.shapes.forEach((s, k) => {
        const c = row.slice(8 + 10 * k, 18 + 10 * k);
        assert.equal(s.kind, c[0] === 0 ? "cylinder" : "mesh");
        if (s.kind === "mesh") assert.match(s.file, /^(duro|hmmwv|longhaul|mtv|unimog|uaz|mrole)\/.*\.obj$/);
        [...s.position, ...s.rotation, s.radius, s.height].forEach((v, i) => close(v, c[i + 1], line));
    });
    const removed = await tireVisualization(module, wheel, json, { ...options, remove: ["tire"] });
    assert.equal(removed.shapes.length, row.at(-1));
}
assert.deepEqual(count, [19, 24 * 16]);

function sameScript(actual, expected) {
    const [a, b] = [actual.split("\n"), expected.split("\n")];
    assert.equal(a.length, b.length);
    a.forEach((line, i) => {
        if (line === b[i]) return;
        const [x, y] = [line.split("\t").map(Number), b[i].split("\t").map(Number)];
        assert.equal(x.length, y.length);
        x.forEach((v, k) => assert.ok(Math.abs(v - y[k]) <= 1.01e-5 * Math.abs(y[k]), `${line} vs ${b[i]}`));
    });
}
const kinds = [0, 0];
for (const section of (await text("models-tire-plots.txt")).split("== ").slice(1)) {
    const end = section.indexOf("\n");
    const [name, file] = section.slice(0, end).split(" ");
    const compiled = models.tirePlots(name, { directory: "out", part: "FL", compiledQuirks: true });
    assert.equal(compiled.path, `out/${file}`);
    sameScript(compiled.script, section.slice(end + 1));
    const plots = models.tirePlots(name, { directory: "out", part: "FL" });
    assert.ok(plots.script.includes("$ForceX << EOD\n0\t0\t0\n0.01\t"));
    assert.ok(plots.script.split("\n").every(l => l.split("'").length % 2 === 1));
    kinds[section.length === end + 1 ? 1 : 0]++;
}
assert.deepEqual(kinds, [2, 10]);

for (const name of ["Duro_RigidTire", "U401_FialaTire", "missing"])
    assert.throws(() => models.tirePlots(name, { directory: ".", part: "FL" }), RangeError);
for (const name of ["Duro_TMeasyTire", "missing"]) assert.throws(() => models.meshTireJson(name), RangeError);
assert.throws(() => models.tirePlots("Duro_TMeasyTire", { directory: "d".repeat(1025), part: "FL" }), RangeError);
assert.throws(() => models.tirePlots("Duro_TMeasyTire", { directory: ".", part: "é".repeat(600) }), RangeError);
assert.throws(() => models.tirePlots("Duro_TMeasyTire", { directory: ".", part: "a\0b" }), RangeError);
// The instance still answers after the refusals.
assert.ok(models.tirePlots("Duro_TMeasyTire", { directory: "d".repeat(1024), part: "FL" }).script.length > 1000);
// The largest accepted names on the instance that holds the text.
const raw = (await WebAssembly.instantiate(module, {})).exports;
const input = new TextEncoder().encode(`Duro_TMsimpleTire\0${"d".repeat(1024)}\0${"n".repeat(1024)}`);
const at = raw.input_buffer(input.length) >>> 0;
new Uint8Array(raw.memory.buffer, at, input.length).set(input);
assert.ok(raw.vehicle_model_tire_plots(false) > 2048);
assert.ok(raw.memory.buffer.byteLength <= 4 * 2 ** 20, `${raw.memory.buffer.byteLength} bytes`);
console.log(`models tire output: ${count[0] + count[1]} records, largest error ${largest.toExponential(1)}`);
