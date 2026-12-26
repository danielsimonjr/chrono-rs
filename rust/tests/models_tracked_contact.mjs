// SetContactMethod and SetChassisCollisionType of the wrapper classes M113 and Marder through Wasm
// (createVehicleModels: trackedModelContact) against the same CSV as models_tracked_contact.rs. Generator:
// src/tests/rust/models-tracked-contact.sh, whose header lists the rows and the eight cases.
// Tolerance, declared before the comparison: 1e-12 m for the box lengths, positions and hull points and 1e-12 for the
// quaternion components (copied parameters and a file of decimal numbers); materials, counts and masks exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const rows = (await readFile(new URL("models-tracked-contact.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const file = name => readFile(new URL(`../../data/vehicle/${name}`, import.meta.url), "utf8");
const m113 = await file("M113/meshes/Chassis_Hulls.obj");
const marder = await file("Marder/Hull.obj");
const cases = [
    {},
    { contactMethod: "smc", chassisCollision: "primitives" },
    { contactMethod: "smc", chassisCollision: "hulls", chassisHulls: m113, trackShoe: "doublePin",
        doublePinShoe: "twoConnectors", trackBushings: true },
    { chassisCollision: "hulls", chassisHulls: m113, trackShoe: "doublePin" },
    { contactMethod: "smc", chassisCollision: "mesh", trackShoe: "bandBushing" },
    { contactMethod: "smc", chassisCollision: "hulls", chassisHulls: marder },
    { chassisCollision: "primitives" },
    { contactMethod: "smc" },
];
const numbers = m => [m.friction, m.restitution, m.youngModulus ?? -1, m.poissonRatio ?? -1, m.kn ?? -1, m.gn ?? -1,
    m.kt ?? -1, m.gt ?? -1];
let worst = 0;
const near = (at, got, expected) => {
    assert.equal(got.length, expected.length, at);
    got.forEach((x, k) => {
        assert.ok(Math.abs(x - expected[k]) <= TOLERANCE, `${at}: ${x} against ${expected[k]}`);
        worst = Math.max(worst, Math.abs(x - expected[k]));
    });
};
let seen = 0;
for (const [c, options] of cases.entries()) {
    const name = c < 5 ? "M113" : "Marder";
    const got = models.trackedModelContact(name, options);
    // The wrapper initializes with the same options, and COLLISION shows the shapes of the compiled class.
    const { system, bodies } = models.trackedModel(name, options);
    const chassisMaterial = bodies[0].material;
    const drawn = models.trackedModelVisuals(name, { ...options, compiledQuirks: true }, { chassis: "collision" });
    for (const r of rows.filter(row => row[1] === c)) {
        const at = `case ${c} row ${r.slice(0, 6)}`;
        seen++;
        if (r[0] === 0) {
            assert.equal(got.contactMethod, r[2] === 1 ? "smc" : "nsc", at);
            assert.equal(got.chassis !== null, r[3] === 1, at);
            const m = got.chassis;
            assert.deepEqual(m ? [m.shapes.length, m.family, m.familyGroup, m.familyMask] : [0, -1, 0, 0], r.slice(4, 8), at);
            assert.equal(system.contactMethod, got.contactMethod, at);
            assert.deepEqual([Number(system.jointSolver === "chrono-bb"), system.maxIterations, system.gravity,
                system.maxPenetrationRecoverySpeed], r.slice(8), at);
        } else if (r[0] === 1) {
            const t = got.tracks[r[2]];
            const material = { 1: t.sprocket, 3: t.idlerWheel, 5: t.roadWheels[r[4]], 6: t.rollers[r[4]], 7: t.shoe[r[5]],
                8: t.shoeSprocket }[r[3]];
            assert.deepEqual(numbers(material), r.slice(6), at);
        } else if (r[0] === 2) {
            const s = got.chassis.shapes[r[2]];
            assert.equal(s.type, ["box", "hull"][r[3]], at);
            near(at, [...(s.type === "hull" ? [s.points.length, 0, 0] : s.size), ...s.position, ...s.rotation], r.slice(4, 14));
            assert.deepEqual(numbers(s.material), r.slice(14), at);
            assert.deepEqual([chassisMaterial.friction, chassisMaterial.restitution], r.slice(14, 16), at);
        } else if (r[0] === 4) {
            if (r[2] < 0) assert.equal(drawn.length, 0, at);
            else near(at, [...drawn[r[2]].shape.size, ...drawn[r[2]].shape.position, ...drawn[r[2]].shape.rotation], r.slice(3));
        } else {
            near(at, got.chassis.shapes[r[2]].points[r[3]], r.slice(4));
        }
    }
    // A track wheel has two shapes of one material.
    const count = kind => rows.filter(r => r[0] === 1 && r[1] === c && r[3] === kind && (kind === 7 || r[5] === 0)).length;
    const all = got.tracks.flatMap(t => [t.roadWheels.length, t.rollers.length, t.shoe.length]);
    assert.equal(all.reduce((a, b) => a + b), count(5) + count(6) + count(7), `case ${c}`);
}
assert.equal(seen, rows.length);

// The documented shapes: the hulls as meshes, or the mesh file of a chassis without collision shapes.
const shown = options => models.trackedModelVisuals("M113", options, { chassis: "collision" }).map(s => s.shape);
const documented = shown({ chassisCollision: "hulls", chassisHulls: m113 });
assert.equal(documented.length, 12);
assert.ok(documented.every(s => s.type === "mesh"));
assert.deepEqual(shown({}).map(s => s.file), ["M113/meshes/Chassis.obj"]);

// Refused: hulls without their file, a file without faces, one above 2^18 bytes, unknown options.
for (const options of [{ chassisCollision: "hulls" }, { chassisHulls: "v 0 0 0\n" }, { chassisHulls: "" },
    { chassisHulls: 3 }, { chassisHulls: m113 + "#".repeat(2 ** 18 - m113.length + 1) }, { chassisCollision: "box" }]) {
    assert.throws(() => models.trackedModelContact("M113", options), Error);
}
// The raw export: the limit counts bytes, a refused call leaves the output of the last accepted one, and the largest
// accepted text keeps the memory of the instance below 96 MiB.
const raw = (await WebAssembly.instantiate(module, {})).exports;
function contact(text) {
    const bytes = new TextEncoder().encode(text);
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.vehicle_model_tracked_contact();
}
// The most faces that fit: every face of its own group makes a hull.
const face = "g\nf 1 2 3\n";
const vertices = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n";
const full = vertices + face.repeat(Math.floor((2 ** 18 - vertices.length) / face.length));
const largest = full + "#".repeat(2 ** 18 - full.length);
const accepted = contact(`M113\0collision=2\0hulls=${largest}`);
assert.ok(accepted > 100000);
const values = () => new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, accepted).slice();
const before = values();
assert.equal(contact(`M113\0collision=2\0hulls=${largest}#`), 0);
assert.equal(contact("M113\0collision=2"), 0);
assert.deepEqual(values(), before);
const memory = raw.memory.buffer.byteLength / 2 ** 20;
assert.ok(memory < 96, `${memory} MiB`);
console.log(`models_tracked_contact: ${seen} rows, largest error ${worst}, ${accepted} values, ${memory} MiB`);
