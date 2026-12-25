// The wrapper classes M113 and Marder through Wasm (createVehicleModels: trackedModel) after Initialize against
// the same CSV as models_tracked_wrapper.rs. Generator: src/tests/rust/models-tracked-wrapper.sh, which sets the
// options of eleven cases and prints the classes that they selected, the shoe counts, the chassis velocity, the drag
// force, the body masses and the poses of the chassis, sprockets, idlers, arms, road wheels, rollers, the first two
// and the last shoe of each side with their connectors and the web segments of the first band shoe. The replay
// sets compiledQuirks: the compiled assemblies build the brake of their class whatever the brake option asks.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|) for positions, velocities, the drag
// force and masses, 1e-12 for the quaternion components (one frame transform of copied parameters); flags, counts
// and classes exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels, inspectConnectedObj } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const rows = (await readFile(new URL("models-tracked-wrapper.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

const pose = { position: [1.5, -2, 0.75], rotation: [Math.cos(0.2), 0, 0, Math.sin(0.2)] };
const cases = [
    {},
    { trackShoe: "doublePin", driveline: "bds", brake: "shafts", ...pose, speed: 2.5 },
    { trackShoe: "doublePin", doublePinShoe: "twoConnectors", trackBushings: true, trackStiffness: true,
        engine: "simple", chassisFixed: true, speed: 1.5 },
    { trackShoe: "bandBushing", engine: "simpleMap", transmission: "automaticSimpleMap", gyration: true,
        aerodynamicDrag: [0.5, 5, 1.2], speed: 3 },
    { trackBushings: true, createTrack: false, transmission: "manualShafts" },
    {},
    { brake: "simple", createTrack: false, engine: "simple", ...pose },
    { trackShoe: "bandBushing", trackBushings: true, trackStiffness: true, transmission: "automaticSimpleCvt",
        chassisFixed: true },
    { brake: "shafts", engine: "simpleMap", transmission: "automaticSimpleMap", aerodynamicDrag: [0.6, 6, 1.25], ...pose,
        speed: 4 },
    { trackShoe: "doublePin", trackBushings: true, trackStiffness: true, driveline: "bds", gyration: true,
        engine: "simpleMap" },
    { trackStiffness: true, transmission: "automaticSimpleMap", speed: -2 },
];
const marder = new Set([5, 6, 8]);
const kinds = ["chassis", "sprocket", "carrier", "idlerWheel", "arm", "roadWheel", "roller", "shoe", "connector0",
    "connector1", "web"];
const parts = ["shafts", "simpleMap", "simple"];

let worst = 0;
function near(what, got, want) {
    const e = Math.abs(got - want) / Math.max(1, Math.abs(want));
    assert.ok(e <= TOLERANCE, `${what}: ${got} against ${want}`);
    worst = Math.max(worst, e);
}

let bodies = 0;
for (const r of rows.filter(row => row[0] === 0)) {
    const c = r[1];
    const v = models.trackedModel(marder.has(c) ? "Marder" : "M113", { ...cases[c], compiledQuirks: true });
    const what = `case ${c}`;
    assert.deepEqual(v.shoes, [r[3], r[4]], what);
    assert.equal(v.fixed, r[5] === 1, what);
    v.velocity.forEach((x, k) => near(what, x, r[6 + k]));
    assert.deepEqual([v.bds, v.gyration], [r[9] === 1, r[10] === 1], what);
    assert.deepEqual(v.brakes, [r[11], r[12]].map(b => (b === 1 ? "shafts" : "simple")), what);
    assert.deepEqual([v.engine, v.transmission], [parts[r[13]] ?? null, parts[r[14]] ?? null], what);
    assert.deepEqual([v.trackBushings, v.trackRsda, v.connectors], [r[15] === 1, r[16] === 1, r[17]], what);
    near(`${what} drag`, v.dragForce, r[18]);
    const list = rows.filter(b => b[0] === 1 && b[1] === c);
    assert.equal(list.length, r[2], what);
    let mass = 0;
    for (const b of list) {
        // The generator numbers the web segments of a band shoe 10 and both connectors of a double-pin shoe 8, 9.
        const body = v.bodies.find(x => x.side === b[2] && x.kind === kinds[b[3]] && x.index === b[4]);
        const at = `${what} body ${b.slice(2, 5)}`;
        assert.ok(body, at);
        mass += body.mass;
        near(at, body.mass, b[5]);
        body.position.forEach((x, k) => near(at, x, b[6 + k]));
        const q = body.rotation;
        const s = q[0] * b[9] + q[1] * b[10] + q[2] * b[11] + q[3] * b[12] < 0 ? -1 : 1;
        q.forEach((x, k) => near(at, s * x, b[9 + k]));
        assert.deepEqual([body.material?.friction ?? -1, body.material?.restitution ?? -1], b.slice(13), at);
        bodies++;
    }
    near(`${what} mass`, mass, r[19]);
}

// The shapes of the Set*VisualizationType methods (models-tracked-wrapper-visual.csv): vehicle 0 M113, 1 M113 band
// bushing, 2 Marder, 3 M113 double pin, 4 with two connectors; in run r subsystem k gets type (k + r) % 4, the shoes
// whose mesh file is missing "none" for "mesh". Per body the count, type, mesh counts (the mesh files as
// inspectConnectedObj reads them without normals and texture coordinates; not for the gear mesh, which is not built),
// and the size, centre and z axis of boxes and cylinders.
const visualRows = (await readFile(new URL("models-tracked-wrapper-visual.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const meshCounts = new Map();
const zeros = new Array(9).fill(0);
async function shapeNumbers(shape) {
    switch (shape.type) {
        case "meshFile": {
            if (!meshCounts.has(shape.file)) {
                const text = await readFile(new URL(`../../data/vehicle/${shape.file}`, import.meta.url), "utf8");
                const obj = await inspectConnectedObj(module, text, { loadNormals: false, loadUV: false });
                meshCounts.set(shape.file, [obj.positions.length / 3, obj.indices.length / 3]);
            }
            return [0, ...meshCounts.get(shape.file), ...zeros];
        }
        case "gearMesh": return [0, Number.NaN, Number.NaN, ...zeros];
        case "mesh": return [0, shape.vertices.length, shape.faces.length, ...zeros];
        case "cylinder": {
            const [a, b] = shape.ends, span = b.map((x, i) => x - a[i]), length = Math.hypot(...span);
            return [1, 0, 0, shape.radius, length, 0, ...a.map((x, i) => (x + b[i]) / 2), ...span.map(x => x / length)];
        }
        case "box": {
            const [w, x, y, z] = shape.rotation;
            return [2, 0, 0, ...shape.size, ...shape.position,
                2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
        }
        case "outline": return [3, 0, 0, ...zeros];
        default: return [4, 0, 0, ...zeros];
    }
}
const subsystems = ["sprocket", "idler", "suspension", "idlerWheel", "roadWheel", "roller", "trackShoe",
    "chassis"];
const visTypes = ["none", "primitives", "mesh", "collision"];
let visualShapes = 0;
for (let vehicle = 0; vehicle < 5; vehicle++) {
    for (let run = 0; run < 4; run++) {
        const visualization = {};
        subsystems.forEach((s, k) => { visualization[s] = visTypes[(k + run) % 4]; });
        if (vehicle !== 2) delete visualization.roller;
        if (vehicle > 1 && visualization.trackShoe === "mesh") visualization.trackShoe = "none";
        const options = [{}, { trackShoe: "bandBushing" }, {}, { trackShoe: "doublePin" },
            { trackShoe: "doublePin", doublePinShoe: "twoConnectors", trackBushings: true }][vehicle];
        const shapes = models.trackedModelVisuals(vehicle === 2 ? "Marder" : "M113", options, visualization);
        const mine = visualRows.filter(r => r[0] === vehicle && r[1] === run);
        const seen = new Set();
        for (const r of mine) {
            const key = r.slice(2, 5).join(" ");
            if (seen.has(key)) continue;
            seen.add(key);
            // The web segments of shoe 0 have the index 1000 * 0 + segment in trackedModel.
            const want = mine.filter(b => b.slice(2, 5).join(" ") === key && b[5] >= 0).map(b => b.slice(6));
            const got = [];
            for (const s of shapes.filter(x => x.side === r[2] && x.kind === kinds[r[3]] && x.index === r[4])) {
                got.push(await shapeNumbers(s.shape));
            }
            const at = `vehicle ${vehicle} run ${run} body ${key}`;
            assert.equal(got.length, want.length, at);
            got.forEach((g, i) => {
                assert.equal(g[0], want[i][0], at);
                if (!Number.isNaN(g[1])) assert.deepEqual(g.slice(1, 3), want[i].slice(1, 3), at);
                // A cylinder is the same with its axis turned round.
                const turned = g[0] === 1 && g.slice(9).reduce((sum, x, k) => sum + x * want[i][9 + k], 0) < 0;
                for (let k = 3; k < 12; k++) near(at, turned && k > 8 ? -g[k] : g[k], want[i][k]);
            });
            visualShapes += want.length;
        }
    }
}
// The Marder shoe names a file that data/vehicle does not hold.
assert.equal(models.trackedModelVisuals("Marder", {}, { trackShoe: "mesh" })[0].shape.file, "vehicle/M113/TrackShoe.obj");
assert.throws(() => models.trackedModelVisuals("M113", {}, { chassis: "hulls" }));
assert.equal(models.trackedModelVisuals("M113").length, 0);

// Refused options throw and change nothing: unknown names and keys, setters of the M113 alone on the Marder, values
// out of range, and options that the port does not build yet.
for (const [name, options] of [
    ["M114", {}],
    ["M113", { tracks: true }],
    ["Marder", { trackShoe: "doublePin" }],
    ["Marder", { trackBushings: true }],
    ["M113", { speed: Number.NaN }],
    ["M113", { rotation: [0, 0, 0, 0] }],
    ["M113", { trackShoe: "bandAncf" }],
    ["M113", { contactMethod: "smc" }],
    ["M113", { chassisCollision: "primitives" }],
    ["M113", { trackShoe: "doublePin", doublePinShoe: "twoConnectors" }],
]) {
    assert.throws(() => models.trackedModel(name, options), Error, `${name} ${JSON.stringify(options)}`);
}
// The raw export: an option takes at most four numbers, refused before they are collected; a refused call leaves
// the output of the last accepted one.
const raw = (await WebAssembly.instantiate(module, {})).exports;
function rawTracked(text) {
    const bytes = new TextEncoder().encode(text);
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.vehicle_model_tracked();
}
const accepted = rawTracked("M113\0rotation=1,0,0,0");
assert.ok(accepted > 16);
const before = new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, accepted).slice();
assert.equal(rawTracked("M113\0rotation=1,0,0,0,0"), 0);
assert.equal(rawTracked(`M113\0position=${Array(1 << 20).fill(1).join(",")}`), 0);
assert.equal(rawTracked(`M113${"\0x=1".repeat(40)}`), 0);
assert.equal(rawTracked("M113\0speed=1\0speed=2"), 0);
assert.deepEqual(new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, accepted).slice(), before);
assert.ok(raw.memory.buffer.byteLength < 96 << 20);

const again = models.trackedModel("M113");
assert.equal(again.bodies.length, models.trackedModel("M113", {}).bodies.length);

console.log(`models_tracked_wrapper.mjs: ${rows.filter(r => r[0] === 0).length} cases, ${bodies} bodies, `
    + `${visualShapes} visual shapes, largest error ${worst.toExponential(3)}`);
