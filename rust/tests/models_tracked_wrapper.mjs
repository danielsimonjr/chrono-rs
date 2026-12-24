// The wrapper classes M113 and Marder through Wasm (createVehicleModels: trackedModel) after Initialize against
// the same CSV as models_tracked_wrapper.rs. Generator: src/tests/rust/models-tracked-wrapper.sh, which sets the
// options of seven cases and prints the classes that they selected, the shoe counts, the chassis velocity, the drag
// force, the body masses and the poses of the chassis, sprockets, idlers, arms, road wheels, rollers, the first two
// and the last shoe of each side with their connectors and the web segments of the first band shoe. The replay
// sets compiledQuirks: the compiled assemblies build the brake of their class whatever the brake option asks.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|) for positions, velocities, the drag
// force and masses, 1e-12 for the quaternion components (one frame transform of copied parameters); flags, counts
// and classes exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleModels } from "../web/chrono.mjs";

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
];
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
    const v = models.trackedModel(c < 5 ? "M113" : "Marder", { ...cases[c], compiledQuirks: true });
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
        bodies++;
    }
    near(`${what} mass`, mass, r[19]);
}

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
    ["M113", { suspensionBushings: true }],
    ["M113", { trackShoe: "doublePin", doublePinShoe: "twoConnectors" }],
]) {
    assert.throws(() => models.trackedModel(name, options), Error, `${name} ${JSON.stringify(options)}`);
}
const again = models.trackedModel("M113");
assert.equal(again.bodies.length, models.trackedModel("M113", {}).bodies.length);

console.log(`models_tracked_wrapper.mjs: ${rows.filter(r => r[0] === 0).length} cases, ${bodies} bodies, `
    + `largest error ${worst.toExponential(3)}`);
