// The visualization and side data of the tracked part classes of the M113 and Marder models through Wasm
// (createVehicleModels: trackedPart, trackedPartVisuals) against the same CSV as models_tracked_visual.rs.
// Generator: src/tests/rust/models-tracked-visual.sh. The part of each body is the description that the vehicle
// description names for that side; the counts of a mesh file are those of inspectConnectedObj without normals and
// texture coordinates, as the model classes read the files.
// Tolerance, declared before the comparison: radii within 1e-15 m (copied parameters); counts, types and names
// exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels, inspectConnectedObj } from "../web/chrono.mjs";

const RADIUS_TOLERANCE = 1e-15;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const vehicles = ["M113_Vehicle_SinglePin", "M113_Vehicle_DoublePin", "M113_Vehicle_BandBushing", "Marder_Vehicle",
    "M113_Vehicle_BandANCF"];
const types = ["none", "primitives", "mesh"];
const codes = { mesh: 0, meshFile: 0, gearMesh: 0, cylinder: 1, box: 2, outline: 3, sphere: 4 };

function input(name, key) {
    return JSON.parse(models.json(name))[key];
}
function part(vehicle, side, kind) {
    const track = vehicle === "M113_Vehicle_BandANCF" ? `M113_TrackAssemblyBandANCF${side ? "Right" : "Left"}` :
        input(vehicle, "Track Assemblies")[side]["Input File"];
    const assembly = JSON.parse(models.json(track));
    switch (kind) {
        case 1: return assembly.Sprocket["Input File"];
        case 3: return input(assembly.Idler["Input File"], "Idler Wheel Input File");
        case 5: return input(assembly["Suspension Subsystems"][0]["Input File"], "Road Wheel Input File");
        case 6: return assembly.Rollers[0]["Input File"];
        default: return assembly["Track Shoes"]["Input File"];
    }
}

const counts = new Map();
async function meshCounts(file) {
    if (!counts.has(file)) {
        const text = await readFile(new URL(`../../data/vehicle/${file}`, import.meta.url), "utf8");
        const obj = await inspectConnectedObj(module, text, { loadNormals: false, loadUV: false });
        counts.set(file, [obj.positions.length / 3, obj.indices.length / 3]);
    }
    return counts.get(file);
}

const lines = (await readFile(new URL("models-tracked-visual.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));
let checked = 0, meshes = 0, gearMeshes = 0;
for (let i = 0; i < lines.length;) {
    const key = lines[i].slice(0, 5).join(",");
    const body = [];
    while (i < lines.length && lines[i].slice(0, 5).join(",") === key)
        body.push(lines[i++]);
    const [vehicle, vis, side, kind, index] = body[0].slice(0, 5).map(Number);
    const name = part(vehicles[vehicle], side, kind);
    const bodies = models.trackedPartVisuals(name, types[vis]);
    const shapes = bodies[kind === 10 ? 1 + index : 0];
    const expected = body.filter(f => f[5] !== "-1");
    assert.equal(shapes.length, expected.length, key);
    for (const [j, shape] of shapes.entries()) {
        const f = expected[j];
        assert.equal(codes[shape.type], Number(f[6]), `${key} ${shape.type}`);
        assert.equal(shape.name, f[10], key);
        if (shape.type === "gearMesh") {
            assert.deepEqual([shape.radius, shape.width, shape.delta], [0.15, 0.03, 0.02]);
            gearMeshes++;
            continue;
        }
        let [nv, nf] = [0, 0];
        if (shape.type === "meshFile") {
            [nv, nf] = await meshCounts(shape.file);
            meshes++;
        } else if (shape.type === "mesh") {
            [nv, nf] = [shape.vertices.length, shape.faces.length];
        }
        assert.equal(nv, Number(f[7]), key);
        assert.equal(nf, Number(f[8]), key);
        assert.ok(Math.abs((shape.radius ?? 0) - Number(f[9])) <= RADIUS_TOLERANCE, key);
        checked++;
    }
}
assert.deepEqual([checked, meshes, gearMeshes], [124, 32, 4]);

// The side of each wheel follows its assembly; shoes have a central pin; the arm bushing of M113_Suspension.
for (const vehicle of vehicles)
    for (const side of [0, 1])
        for (const kind of vehicle.startsWith("Marder") ? [3, 5, 6] : [3, 5])
            assert.equal(models.trackedPart(part(vehicle, side, kind)).side, side ? "RIGHT" : "LEFT");
for (const shoe of ["M113_TrackShoeSinglePin", "M113_TrackShoeDoublePin", "M113_TrackShoeDoublePinTwoConnectors",
    "M113_TrackShoeBandBushing", "M113_TrackShoeBandANCF", "Marder_TrackShoeSinglePin"])
    assert.equal(models.trackedPart(shoe).guidePin, "CENTRAL_PIN");
for (const shoe of ["M113_TrackShoeBandBushing", "M113_TrackShoeBandANCF"])
    assert.equal(models.trackedPart(shoe).treadMeshName, "M113_Tread");
// An ANCF web is no body: only the tread has shapes.
assert.equal(models.trackedPartVisuals("M113_TrackShoeBandANCF", "primitives").length, 1);
assert.deepEqual(models.trackedPart("M113_Suspension_Right").armBushing, [35e6, 100, 300, 100]);
const none = models.trackedPart("Marder_Suspension_Left");
assert.deepEqual(none, { side: null, mesh: null, guidePin: null, treadMeshName: null, armBushing: null });

// Rejections: unknown names, classes without shapes, an unknown visualization type.
assert.throws(() => models.trackedPart("no such class"), RangeError);
assert.throws(() => models.trackedPartVisuals("M113_SimpleDriveline", "mesh"), RangeError);
// The chassis: its mesh file, and two boxes.
assert.equal(models.trackedPartVisuals("M113_Chassis", "mesh").flat()[0].file, "M113/meshes/Chassis.obj");
assert.equal(models.trackedPartVisuals("M113_Chassis", "primitives").flat().length, 2);
assert.throws(() => models.trackedPartVisuals("M113_IdlerWheelLeft", "solid"));
assert.throws(() => models.trackedPart("x".repeat(1025)));
console.log(`models_tracked_visual.mjs: ${checked} shapes, ${meshes} mesh files, ${gearMeshes} gear meshes`);
