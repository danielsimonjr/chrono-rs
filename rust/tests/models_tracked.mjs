// The tracked vehicle model classes of chrono_models/vehicle (M113 and Marder) against the descriptions that
// createVehicleModels returns through Wasm: the same CSV as models_tracked.rs. Generator:
// src/tests/rust/models-tracked.sh. Each description goes through the track exports of a system (trackShoe,
// trackBandShoe, trackSprocket, trackAssembly, trackBrake, trackWheel, trackIdler with trackIdlerTension,
// trackDamperSuspension with trackDamperLoads, trackedVehicle) and the chassis through addChassis; a part named
// by an assembly or a vehicle is the description of that name. The wheel contact stiffness and damping and the
// visualization radii of the idler carrier and the suspension arm have no Wasm getter and are compared natively
// only.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const world = await createSystem(module);
// The engines and transmissions have their own replay, models_tracked_powertrain.mjs.
const names = models.classes().filter(c => (c.vehicle === "m113" || c.vehicle === "marder")
    && !/Engine|Transmission/.test(c.name)).map(c => c.name);
const rows = (await readFile(new URL("models-tracked.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
// One row for each description, and the layers of the two ANCF assemblies (group 10) after theirs.
const layerRows = rows.filter(row => row[1] === 10).length;
assert.equal(layerRows, names.filter(name => /BandANCF(Left|Right)$/.test(name)).length);
assert.equal(layerRows, 2);
assert.equal(rows.length, names.length + layerRows);

// Every description that a description names, and those that they name in turn.
function catalog(json) {
    const parts = {};
    const pending = [json];
    while (pending.length > 0) {
        for (const [, name] of pending.pop().matchAll(/Input File"\s*:\s*"([^"]+)"/g)) {
            if (parts[name] === undefined) {
                parts[name] = models.json(name);
                pending.push(parts[name]);
            }
        }
    }
    return parts;
}

const origin = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
let worst = 0, count = 0;
const groups = new Array(11).fill(0);
// Compare actual[i] with the CSV value at column index[i] of the group numbers.
function compare(name, expected, actual, index = actual.map((_, i) => i)) {
    actual.forEach((a, i) => {
        const e = expected[index[i]];
        assert.ok(e !== undefined, `${name} column ${index[i]}`);
        const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
        worst = Math.max(worst, error);
        assert.ok(error < TOLERANCE, `${name} column ${index[i]}: ${a} against ${e}`);
        count++;
    });
}
const range = (a, b) => Array.from({ length: b - a }, (_, i) => a + i);

let next = 0;
for (const row of rows) {
    const n = row[0];
    // The layers of an ANCF belt follow the row of their assembly.
    if (row[1] !== 10) next++;
    assert.equal(n + 1, next);
    const group = row[1], e = row.slice(2), name = names[n], json = models.json(name);
    groups[group]++;
    if (group === 0) {
        const template = JSON.parse(json).Template, band = template.startsWith("TrackShoeBand");
        const numbers = band ? [2, ...world.trackBandShoe(json).numbers] : world.trackShoe(json).numbers;
        if (!band) assert.equal(numbers.length, e.length, name);
        const ancf = template === "TrackShoeBandANCF";
        if (ancf) {
            const { nodes, elements, steelThickness } = world.trackBandShoe(json).ancf;
            assert.deepEqual([nodes === 8 ? 1 : 0, ...elements, steelThickness], e.slice(-4));
        }
        const shoe = ancf ? e.slice(0, -4) : e;
        compare(name, shoe, numbers.slice(0, shoe.length));
    } else if (group === 1) {
        const numbers = world.trackSprocket(json).numbers;
        assert.equal(numbers.length, e.length, name);
        compare(name, e, numbers);
    } else if (group === 2) {
        const numbers = world.trackAssembly(json, catalog(json)).numbers;
        assert.equal(numbers.length, e.length, name);
        compare(name, e, numbers);
    } else if (group === 3) {
        const b = world.trackBrake(json);
        compare(name, e, [b.template === "TrackBrakeShafts" ? 1 : 0, b.maxTorque, b.inertia]);
    } else if (group === 4) {
        // Mass, inertia, radius, width, gap, friction and restitution.
        const w = world.trackWheel(json, origin, [0, 0, 0]);
        assert.equal(w.template, "DoubleTrackWheel");
        compare(name, e, [w.mass, ...w.inertia, w.radius, w.width, w.gap, w.friction, w.restitution], range(0, 9));
    } else if (group === 5) {
        const i = world.trackIdler(json, origin, [0, 0, 0]);
        assert.equal(i.template, "TranslationalIdler");
        // Carrier mass and inertia, pitch angle, free length; with no pitch the carrier frame is the chassis
        // frame, and the wheel and the tensioner points (chassis, carrier) are the points of the class.
        assert.equal(e[5], 0, name);
        compare(name, e, [i.carrierMass, ...i.carrierInertia, i.pitchAngle, ...i.wheel,
            ...i.tensioner.points[0], ...i.tensioner.points[1], i.tensioner.freeLength],
            [0, 1, 2, 3, 5, 9, 10, 11, 18, 19, 20, 15, 16, 17, 21]);
        const forces = [];
        for (const dl of [-0.1, 0, 0.05]) for (const rate of [-1, 0, 2])
            forces.push(world.trackIdlerTension(json, e[21] + dl, rate));
        compare(name, e, forces, range(22, 31));
    } else if (group === 6) {
        const s = world.trackDamperSuspension(json, origin, [0, 0, 0]);
        assert.equal(s.template, "TranslationalDamperSuspension");
        compare(name, e, [s.armMass, ...s.armInertia, s.restAngle, ...s.chassisPin, ...s.wheelPin,
            ...s.shock.chassis, ...s.shock.arm], [0, 1, 2, 3, 5, ...range(9, 21)]);
        const loads = [];
        for (const angle of [-0.3, 0, 0.2]) for (const rate of [-1, 0, 2])
            loads.push(world.trackDamperLoads(json, angle, rate, 0).springTorque);
        for (const rate of [-0.5, 0, 0.8]) loads.push(world.trackDamperLoads(json, 0, 0, rate).shock);
        compare(name, e, loads, range(21, 33));
    } else if (group === 7) {
        // The driveline of the first vehicle that names it.
        const vehicle = names.find(v => JSON.parse(models.json(v)).Template === "TrackedVehicle"
            && JSON.parse(models.json(v)).Driveline["Input File"] === name);
        const d = world.trackedVehicle(models.json(vehicle), catalog(models.json(vehicle))).driveline;
        compare(name, e, d.template === "SimpleTrackDriveline" ? [0, d.bias]
            : [1, d.driveshaftInertia, d.boxInertia, d.ratio, d.lockingLimit]);
    } else if (group === 8) {
        const chassis = await createSystem(module, [0, 0, -9.81]);
        chassis.addChassis(json);
        const { mass, center, inertia } = chassis.massProperties();
        const driver = JSON.parse(json)["Driver Position"];
        compare(name, e, [mass, ...center, ...inertia.flat(), ...driver.Location, ...driver.Orientation]);
    } else if (group === 10) {
        const { rubber, steel, layers, damping, contactMaterial: m, contact } =
            world.trackAncfBelt(json, catalog(json), { contact: "triangles" });
        const flat = l => [l.density, ...l.young, ...l.poisson, ...l.shear];
        compare(name, e, [...flat(rubber), ...flat(steel), ...layers.map(l => l.angle * Math.PI / 180), damping,
            m.friction, m.restitution, m.kn, m.gn, contact.faces.length > 0 ? 1 : 0]);
    } else {
        const v = world.trackedVehicle(json, catalog(json));
        const side = s => [s.shoes, ...s.sprocket, ...s.idlerWheel];
        compare(name, e, [...v.offsets, v.chassisMass, ...side(v.left), ...side(v.right)]);
        assert.equal(e.length, 17);
    }
}
assert.equal(next, names.length);
assert.ok(groups.every(g => g > 0), groups.join(","));
console.log(`tracked models: ${rows.length} descriptions, ${count} values, largest relative error ${worst.toExponential(2)}`);

// Rejections: an unknown name, an assembly whose part is missing, a part of the other pin layout.
assert.throws(() => models.json("M113_TrackAssemblySinglePin"), RangeError);
const left = models.json("M113_TrackAssemblySinglePinLeft");
const parts = catalog(left);
const missing = { ...parts };
delete missing.M113_Idler_Left;
assert.throws(() => world.trackAssembly(left, missing));
assert.throws(() => world.trackAssembly(left, { ...parts, M113_SprocketSinglePinLeft: models.json("M113_SprocketDoublePinLeft") }));
assert.equal(world.trackAssembly(left, parts).shoes, 63);
console.log("tracked model rejections: ok");

// BrakeType: the M113 and Marder assemblies build one brake whatever their brake type. trackedJson gives the brake
// of the requested type, and with compiledQuirks the brake of the classes.
function brakeOf(name, brake, quirks) {
    const text = models.trackedJson(name, brake, quirks);
    const file = JSON.parse(text).Brake["Input File"];
    return world.trackBrake(models.trackedJson(file, brake, quirks)).template;
}
for (const name of ["M113_TrackAssemblySinglePinLeft", "M113_TrackAssemblyDoublePinRight",
    "M113_TrackAssemblyBandBushingLeft", "Marder_TrackAssemblySinglePinRight"]) {
    assert.equal(brakeOf(name, "shafts", false), "TrackBrakeShafts", name);
    assert.equal(brakeOf(name, "simple", false), "TrackBrakeSimple", name);
    const built = name.startsWith("M113") ? "TrackBrakeSimple" : "TrackBrakeShafts";
    assert.equal(brakeOf(name, "shafts", true), built, name);
    assert.equal(brakeOf(name, "simple", true), built, name);
}
assert.equal(models.trackedJson("M113_Idler_Left", "shafts"), models.json("M113_Idler_Left"));
assert.throws(() => models.trackedJson("M113_Idler", "shafts"), RangeError);
assert.throws(() => models.trackedJson("M113_Idler_Left", "band"));
console.log("tracked brake types: ok");

// The 127 shoes of M113_Vehicle_SinglePin after Initialize at the origin (models-tracked-shoes.csv) against the
// chain that singlePinTrack lays out from the table: the sprocket, idler and road wheel centres of each track
// description at its offset, the sprocket and wheel radii and the shoe pitch and height.
// Tolerance, declared before the comparison: 1e-12 m and 1e-12 on the quaternion, sign fixed by e0.
const shoeRows = (await readFile(new URL("models-tracked-shoes.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const vehicle = JSON.parse(models.json("M113_Vehicle_SinglePin"));
let shoeWorst = 0, shoeCount = 0;
for (const [side, track] of vehicle["Track Assemblies"].entries()) {
    const offset = track.Offset, text = models.json(track["Input File"]), a = JSON.parse(text);
    const numbers = world.trackAssembly(text, catalog(text)).numbers;
    const shoe = world.trackShoe(models.json(a["Track Shoes"]["Input File"]));
    const chassis = { position: [0, offset, 0], rotation: [1, 0, 0, 0] };
    const roadWheels = a["Suspension Subsystems"].map(s =>
        world.trackDamperSuspension(models.json(s["Input File"]), chassis, s.Location).wheelPin);
    const n = a["Suspension Subsystems"].length, k = 22 + 3 * n;
    const chain = world.singlePinTrack({ count: a["Track Shoes"]["Number Shoes"], sprocketRadius: numbers[k + 1],
        idlerRadius: numbers[k + 2], wheelRadius: numbers[k + 3], pitch: shoe.pitch, height: shoe.height,
        sprocket: a.Sprocket.Location.map((x, i) => x + chassis.position[i]),
        idler: a.Idler.Location.map((x, i) => x + chassis.position[i]), roadWheels });
    assert.ok(chain.missingDistance <= 0);
    for (const [i, s] of chain.shoes.entries()) {
        const row = shoeRows[shoeCount++];
        assert.deepEqual(row.slice(0, 2), [side, i]);
        const sign = (s.orientation[0] >= 0) === (row[5] >= 0) ? 1 : -1;
        [...s.position, ...s.orientation.map(x => sign * x)].forEach((v, j) => {
            const d = Math.abs(v - row[2 + j]);
            shoeWorst = Math.max(shoeWorst, d);
            assert.ok(d < 1e-12, `side ${side} shoe ${i} field ${j}: ${v} against ${row[2 + j]}`);
        });
    }
}
assert.equal(shoeCount, shoeRows.length);
console.log(`M113 single-pin shoes: ${shoeCount}, largest difference ${shoeWorst.toExponential(2)}`);

// Every body of the five vehicles after Initialize at the origin (models-tracked-bodies.csv: vehicle, side, kind,
// index, mass, centre of mass, position, rotation e0..e3) against trackedVehicleBodies, which reads the vehicle
// description and each part that it names with the port reader and places the bodies.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|), the sign of the quaternion fixed by
// its largest component.
const bodyRows = (await readFile(new URL("models-tracked-bodies.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kinds = ["chassis", "gear", "idlerCarrier", "idlerWheel", "arm", "roadWheel", "roller", "shoe",
    "connectorLeft", "connectorRight", "webSegment"];
let bodyWorst = 0, bodyCount = 0, bandBodies = 0;
for (const [v, name] of ["M113_Vehicle_SinglePin", "M113_Vehicle_DoublePin", "M113_Vehicle_BandBushing",
    "Marder_Vehicle", "M113_Vehicle_BandANCF"].entries()) {
    const json = models.json(name);
    const bodies = world.trackedVehicleBodies(json, catalog(json));
    let k = 0;
    for (const row of bodyRows.filter(r => r[0] === v)) {
        if ((v === 2 || v === 4) && (row[2] === 7 || row[2] === 10)) bandBodies++;
        const b = bodies[k++];
        assert.ok(b, `${name}: no body for ${row.slice(1, 4)}`);
        assert.deepEqual([b.side, kinds.indexOf(b.kind), b.index], row.slice(1, 4), name);
        const e = row.slice(11, 15);
        const big = e.reduce((m, x, i) => Math.abs(x) > Math.abs(e[m]) ? i : m, 0);
        const sign = (b.rotation[big] >= 0) === (e[big] >= 0) ? 1 : -1;
        [b.mass, ...b.com, ...b.position, ...b.rotation.map(x => sign * x)].forEach((a, j) => {
            const x = row[4 + j], error = Math.abs(a - x) / Math.max(1, Math.abs(x));
            bodyWorst = Math.max(bodyWorst, error);
            assert.ok(error < 1e-12, `${name} body ${row.slice(1, 4)} field ${j}: ${a} against ${x}`);
        });
        bodyCount++;
    }
    assert.equal(k, bodies.length, `${name}: more bodies than C++`);
}
assert.equal(bandBodies, 3 * 211);
// A broken part file stops the placement.
const single = models.json("M113_Vehicle_SinglePin"), singleParts = catalog(single);
assert.throws(() => world.trackedVehicleBodies(single, { ...singleParts, M113_SprocketSinglePinLeft: "{}" }));
assert.throws(() => world.trackedVehicleBodies(single, singleParts, { position: [0, 0, 0], rotation: [2, 0, 0, 0] }));
console.log(`tracked vehicle bodies: ${bodyCount}, largest relative error ${bodyWorst.toExponential(2)}; ${bandBodies} band bodies`);
