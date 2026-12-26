// The drawings and files of tracked vehicle parts through Wasm, against the rows of src/tests/rust/track-outputs.sh.
// Tolerances as in track_outputs.rs: 1e-15 m for the vertices, 1e-14 for the unit normals, all else equal.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

// Keep the instance that holds the meshes and the files, to read its memory size.
let instance;
const instantiate = WebAssembly.instantiate.bind(WebAssembly);
WebAssembly.instantiate = async (...a) => {
    const r = await instantiate(...a);
    instance = r instanceof WebAssembly.Instance ? r : r.instance;
    return r;
};
const source = await readFile(process.argv[2]);
const file = path => readFile(new URL(`../../data/vehicle/M113/${path}`, import.meta.url), "utf8");
const lines = (await readFile(new URL("track-outputs.csv", import.meta.url), "utf8")).trimEnd().split("\n");
const rows = kind => lines.filter(l => l.startsWith(`${kind},`)).map(l => l.slice(kind.toString().length + 1));
const numbers = (kind, id) => rows(kind).map(l => l.split(",").map(Number)).filter(r => id === undefined || r[0] === id);
const text = (kind, id) => rows(kind).filter(l => l.startsWith(`${id},`)).map(l => `${l.slice(2)}\n`).join("");
const models = await createVehicleModels(source);
const system = await createSystem(source);

const gears = [await file("sprocket/M113_SprocketSinglePin_Left.json"),
    await file("sprocket/M113_SprocketDoublePin_Left.json"), await file("sprocket/M113_SprocketBand_Left.json"),
    models.json("Marder_SprocketSinglePinLeft"), models.json("M113_SprocketDoublePinLeft")];
let worst = 0;
for (const [k, json] of gears.entries()) {
    const [[, radius, width, delta, points, nv, nf, nn]] = numbers(0, k);
    const { mesh, normals, normalIndices } = system.trackGearMesh(json, { radius, width, delta });
    assert.deepEqual([mesh.positions.length, mesh.indices.length, normals.length], [3 * nv, 3 * nf, 3 * nn]);
    assert.equal(nv, 8 * points);
    const compare = (got, kind, limit) => numbers(kind, k).flatMap(r => r.slice(1)).forEach((v, i) => {
        const e = Math.abs(got[i] - v);
        assert.ok(e <= limit, `gear ${k}, ${kind}, ${i}: ${e}`);
        worst = Math.max(worst, e);
    });
    compare(mesh.positions, 1, 1e-15);
    compare(normals, 3, 1e-14);
    const faces = numbers(2, k);
    assert.deepEqual(Array.from(mesh.indices), faces.flatMap(r => r.slice(1, 4)));
    assert.deepEqual(Array.from(normalIndices), faces.flatMap(r => r.slice(4)));
}
const size = { radius: 0.15, width: 0.03, delta: 0.05 };
for (const bad of [{ radius: 0 }, { width: -1 }, { delta: 0 }, { delta: 1e-4 }, { delta: NaN }, { radius: Infinity }])
    assert.throws(() => system.trackGearMesh(gears[0], { ...size, ...bad }), RangeError);
assert.throws(() => system.trackGearMesh("{}", size), RangeError);
// The finest accepted outline: below 4096 points, and one more step down is refused.
let finest = 1e-3, refused = 1e-5;
const accepts = delta => { try { return system.trackGearMesh(gears[0], { ...size, delta }); } catch { return null; } };
while (finest - refused > 1e-9) {
    const middle = (finest + refused) / 2;
    if (accepts(middle)) finest = middle; else refused = middle;
}
const largest = accepts(finest).mesh.positions.length / 24;
assert.ok(largest > 4000 && largest <= 4096, `${largest} points`);

const shoe = await file("track_shoe/M113_TrackShoeBandBushing.json");
for (const k of [0, 1]) {
    const [[, tread, web, mass, ...box]] = numbers(4, k);
    const meshName = text(6, k).trimEnd();
    const got = system.trackBandTread(shoe, k ? { meshName } : {});
    assert.equal(got.meshName, meshName);
    assert.equal(got.mass, mass);
    assert.equal(tread + web, mass);
    assert.deepEqual(got.web.center, box.slice(0, 3));
    got.web.size.forEach((v, i) => assert.ok(Math.abs(v - box[3 + i]) <= 1e-16));
    assert.equal(got.wavefront, text(7, k));
    // The name of the JSON shoe has spaces: PovRay cannot read the file that C++ writes with it.
    assert.equal(got.povray, k ? text(8, k) : null);
}
for (const [index, ...color] of numbers(5)) assert.deepEqual(system.trackBandTread(shoe, { index }).color, color);
for (const bad of [{ index: -1 }, { index: 0.5 }, { meshName: "a\nb" }, { meshName: 3 }])
    assert.throws(() => system.trackBandTread(shoe, bad), RangeError);
assert.throws(() => system.trackBandTread(gears[0]), RangeError);

const point = (r, i) => r.slice(i, i + 3);
const steps = numbers(9).map(r => ({ time: r[0], started: r[1] === 1, sprocket: point(r, 2), idler: point(r, 5),
    roadWheels: [0, 1, 2, 3, 4].map(i => point(r, 8 + 3 * i)) }));
assert.equal(steps.length, 60);
assert.equal(system.trackRigPlot(0.0035, steps), rows(10).map(l => `${l}\n`).join(""));
assert.equal(system.trackRigPlot(0.0035, steps.slice(0, 10)), "");
for (const bad of [[-1, steps], [0.1, [{ ...steps[0], started: 1 }]], [0.1, [steps[0], { ...steps[1], roadWheels: [] }]],
    [0.1, [{ ...steps[0], roadWheels: Array(65).fill([0, 0, 0]) }]], [0.1, [{ ...steps[0], time: NaN }]]])
    assert.throws(() => system.trackRigPlot(...bad), RangeError);
assert.deepEqual(rows(11), [system.trackRigRoadMessage()]);
// The longest plot of the largest rig; one step more is refused.
const wheels = Array(64).fill([1 / 3, 1 / 3, 1 / 3]);
const most = Math.floor((2 ** 20 - 2) / 200);
const long = Array.from({ length: most + 1 }, (_, i) => ({ time: i + 1, started: true, sprocket: [1 / 3, 1, 1], idler: [1, 1, 1],
    roadWheels: wheels }));
assert.equal(system.trackRigPlot(0.5, long.slice(0, most)).split("\n").length, most + 1);
assert.throws(() => system.trackRigPlot(0.5, long), RangeError);
// The raw export refuses the same input.
const raw = [0.5, 64, ...long.flatMap(s => [s.time, 1, ...s.sprocket, ...s.idler, ...s.roadWheels.flat()])];
new Float64Array(instance.exports.memory.buffer, instance.exports.mesh_values(raw.length) >>> 0, raw.length).set(raw);
assert.equal(instance.exports.track_rig_plot(), 0);
const memory = instance.exports.memory.buffer.byteLength / 1048576;
assert.ok(memory < 96, `${memory} MiB`);
console.log(`track outputs: largest error ${worst.toExponential(1)}, ${largest} gear points, ${most} plot steps, ${memory.toFixed(1)} MiB`);
