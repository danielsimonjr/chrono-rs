// Track shoe, sprocket and track assembly description files of the M113, M113_RS and Marder vehicles, replayed
// through Wasm against the values that the real Chrono file constructors hold. The CSV comes from
// src/tests/rust/track-parts.sh and is the file that the native test reads. Tolerance: 2e-15 relative, the
// decimal conversion of RapidJSON; material coefficients are Chrono floats and compare exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 2e-15;
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("track-parts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const data = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");

const SHOES = ["M113/track_shoe/M113_TrackShoeSinglePin.json", "M113/track_shoe/M113_TrackShoeDoublePin.json",
    "M113_RS/track_shoe/M113_TrackShoeSinglePin.json", "Marder/track_shoe/singlePin.json"];
const SPROCKETS = ["M113/sprocket/M113_SprocketSinglePin_Left.json", "M113/sprocket/M113_SprocketSinglePin_Right.json",
    "M113/sprocket/M113_SprocketDoublePin_Left.json", "M113/sprocket/M113_SprocketDoublePin_Right.json",
    "M113_RS/sprocket/M113_SprocketSinglePin_Left.json", "M113_RS/sprocket/M113_SprocketSinglePin_Right.json",
    "Marder/sprocket/sprocketSingle0.json", "Marder/sprocket/sprocketSingle1.json",
    "M113/sprocket/M113_SprocketBand_Left.json", "M113/sprocket/M113_SprocketBand_Right.json"];
const BRAKES = ["M113/brake/M113_TrackBrakeSimple.json", "M113/brake/M113_TrackBrakeShafts.json",
    "M113_RS/brake/M113_TrackBrakeSimple.json", "M113_RS/brake/M113_TrackBrakeShafts.json",
    "Marder/brake/brake_simple.json", "Marder/brake/brake_shafts.json"];
const ASSEMBLIES = ["M113/track_assembly/M113_TrackAssemblySinglePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblySinglePin_Right.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json",
    "M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Right.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Translational_Left.json",
    "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Translational_Right.json",
    "Marder/track_assembly/assembly_sp_bushings_shafts_0.json", "Marder/track_assembly/assembly_sp_bushings_shafts_1.json",
    "Marder/track_assembly/assembly_sp_bushings_simple_0.json", "Marder/track_assembly/assembly_sp_bushings_simple_1.json",
    "Marder/track_assembly/assembly_sp_joints_shafts_0.json", "Marder/track_assembly/assembly_sp_joints_shafts_1.json",
    "M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json", "M113/track_assembly/M113_TrackAssemblyBandBushing_Right.json"];

// Every file that an assembly names, and every file that those files name in turn.
async function catalog(path, parts = {}) {
    const text = await data(path);
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g)) {
        if (!(name in parts)) {
            parts[name] = await data(name);
            await catalog(name, parts);
        }
    }
    return parts;
}

let worst = 0;
function compare(actual, expected, context) {
    assert.equal(actual.length, expected.length, context);
    actual.forEach((a, k) => {
        const e = expected[k];
        const error = e === 0 ? Math.abs(a) : Math.abs(a - e) / Math.abs(e);
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `${context} number ${k}: ${a} vs ${e}`);
    });
}

const count = [0, 0, 0, 0];
for (const [group, file, ...expected] of rows) {
    const context = `group ${group} file ${file}`;
    if (group === 0) {
        const shoe = world.trackShoe(await data(SHOES[file]));
        assert.equal(shoe.template, expected[0] === 1 ? "TrackShoeDoublePin" : "TrackShoeSinglePin");
        compare(shoe.numbers, expected, context);
    } else if (group === 1) {
        const sprocket = world.trackSprocket(await data(SPROCKETS[file]));
        assert.equal(sprocket.template, ["SprocketSinglePin", "SprocketDoublePin", "SprocketBand"][expected[0]]);
        compare(sprocket.numbers, expected, context);
    } else if (group === 3) {
        const brake = world.trackBrake(await data(BRAKES[file]));
        assert.equal(brake.template, expected[0] === 1 ? "TrackBrakeShafts" : "TrackBrakeSimple");
        compare([expected[0], brake.maxTorque, brake.inertia], expected, context);
    } else {
        const assembly = world.trackAssembly(await data(ASSEMBLIES[file]), await catalog(ASSEMBLIES[file]));
        assert.equal(assembly.template, ["TrackAssemblySinglePin", "TrackAssemblyDoublePin", "TrackAssemblyBandBushing"][expected[0]]);
        compare(assembly.numbers, expected, context);
    }
    count[group]++;
}
assert.deepEqual(count, [SHOES.length, SPROCKETS.length, ASSEMBLIES.length, BRAKES.length]);
console.log(`track parts: ${count.join(", ")} files, largest relative error ${worst.toExponential(3)}`);

// Named fields.
const single = world.trackShoe(await data(SHOES[0]));
assert.deepEqual([single.height, single.pitch, single.mass, single.materials, single.shapes], [0.06, 0.154, 18.02, 3, 5]);
const double = world.trackShoe(await data(SHOES[1]));
assert.deepEqual([double.oneConnector, double.width, double.length], [true, 0.2781, 0.0984]);
const gear = world.trackSprocket(await data(SPROCKETS[2]));
assert.deepEqual([gear.template, gear.teeth, gear.assemblyRadius], ["SprocketDoublePin", 10, 0.242]);
const marder = world.trackAssembly(await data(ASSEMBLIES[8]), await catalog(ASSEMBLIES[8]));
assert.deepEqual([marder.shoes, marder.suspensions, marder.rollers], [77, 6, 3]);
assert.deepEqual(marder.rsda, { stiffness: 100, damping: 1 });
assert.deepEqual(marder.bushing, [3e7, 100, 300, 100, 0, 0, 0, 0]);

// Rejections.
const shoeText = await data(SHOES[0]);
const sprocketText = await data(SPROCKETS[0]);
const assemblyText = await data(ASSEMBLIES[0]);
const parts = await catalog(ASSEMBLIES[0]);
for (const bad of ["", "{}", shoeText.replace("TrackShoeSinglePin", "TrackShoeBandBushing"),
    shoeText.replace('"Height": 0.06', '"Height": 0'), shoeText.replace('"Material Index": 2', '"Material Index": 3'),
    shoeText.replace('"Type": "BOX"', '"Type": "TORUS"'), shoeText.replace("Cylinder Shape", "Cylinder Shapes")]) {
    assert.throws(() => world.trackShoe(bad), bad.slice(0, 40));
}
for (const bad of ["{}", sprocketText.replace("SprocketSinglePin", "SprocketBand"), sprocketText.replace("Arc Radius", "Arc"),
    sprocketText.replace(/"Number Teeth":\s*10/, '"Number Teeth": 2.5')]) {
    assert.throws(() => world.trackSprocket(bad), bad.slice(0, 40));
}
for (const bad of [assemblyText.replace("Number Shoes", "Shoes"), assemblyText.replace("TrackAssemblySinglePin", "Other")]) {
    assert.throws(() => world.trackAssembly(bad, parts));
}
const missing = { ...parts };
delete missing["M113/idler_wheel/M113_DoubleIdlerWheel_Left.json"];
assert.throws(() => world.trackAssembly(assemblyText, missing));
const doubleShoe = await data(SHOES[1]);
assert.throws(() => world.trackAssembly(assemblyText, {
    ...parts, "M113/track_shoe/M113_TrackShoeSinglePin.json": doubleShoe }));
console.log("track parts: rejections ok");

// GetTemplateName of the wheel, idler and suspension templates (as template_name of the Rust readers in
// track_parts.rs): no file has a single wheel or a rotational damper, so those replace the template key.
const origin = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const wheelText = await data("M113/road_wheel/M113_DoubleRoadWheel_Left.json");
assert.equal(world.trackWheel(wheelText, origin, [0, 0, 0]).template, "DoubleTrackWheel");
assert.equal(world.trackWheel(wheelText.replace('"DoubleTrackWheel"', '"SingleTrackWheel"'), origin, [0, 0, 0])
    .template, "SingleTrackWheel");
assert.equal(world.trackIdler(await data("M113/idler/M113_DoubleIdler_Left.json"), origin, [0, 0, 0]).template,
    "TranslationalIdler");
assert.equal(world.trackIdler(await data("M113_RS/idler/M113_DoubleIdler_Distance_Left.json"), origin, [0, 0, 0])
    .template, "DistanceIdler");
const damperText = await data("M113/suspension/M113_TranslationalDamperSuspension_Left.json");
assert.equal(world.trackDamperSuspension(damperText, origin, [0, 0, 0]).template, "TranslationalDamperSuspension");
assert.equal(world.trackDamperSuspension(damperText.replace('"TranslationalDamperSuspension"',
    '"RotationalDamperSuspension"'), origin, [0, 0, 0]).template, "RotationalDamperSuspension");
console.log("track parts: templates ok");
