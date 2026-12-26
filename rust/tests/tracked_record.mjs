// Track and tracked vehicle records against the compiled ChTrackedVehicle, ChTrackAssembly and the parts of a track of
// the M113 and the Marder. The table is that of tracked_record.rs.
// Usage: node tracked_record.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSystem, createTrackedVehicleRecord, createVehicleCore, createVehicleModels } from "../web/chrono.mjs";
import { difference, leaves, logged, readTable } from "./common/vehicle_record.mjs";

const TOLERANCE = 4e-15, INSTALLED = 2e-14;
const wasm = readFileSync(process.argv[2]);
const { rows, input, compare } = readTable(new URL("tracked-record.csv", import.meta.url));
const quirks = { compiledQuirks: true };
const query = (c, name) => JSON.parse(rows(c, "query").find(r => r.key === name).value);
const flags = (await createVehicleCore(wasm)).constants().collisionFlag;

let exported = 0;
const m113 = await createTrackedVehicleRecord(wasm, input(0));
assert.deepEqual([m113.name, m113.template], ["M113", "TrackedVehicle"]);
const fresh = m113.record;
m113.setTrackAssemblyOutput("left", true, quirks);
for (const part of ["sprocket", "suspension", "roadWheel", "shoe"]) m113.setVisualization(part, "primitives");
for (const part of ["idler", "idlerWheel"]) m113.setVisualization(part, "mesh");
const marder = await createTrackedVehicleRecord(wasm, input(2));
marder.setVisualization("roller", "primitives");
for (const [c, car] of [[0, m113], [2, marder]]) {
    exported = Math.max(exported, compare(c, car.componentList(quirks), TOLERANCE));
    assert.ok("driveline" in car.componentList() && !("driveline" in car.componentList(quirks)));
    assert.deepEqual(car.subsystemTypes().trimEnd().split("\n"), rows(c, "log").map(r => JSON.parse(r.value)));
    const ids = rows(c, "bodies").map(r => Number(r.value));
    assert.deepEqual(car.bodyList(quirks).map(b => b.id), ids);
    assert.equal(car.bodyList().length, ids.length + 2 + 2 * car.track("left").suspensions.length);
    assert.equal(car.hasBushings(), query(c, "HasBushings"));
    ["left", "right"].forEach((side, i) =>
        assert.ok(Math.abs(car.trackLength(side) - query(c, `ReportTrackLength${i}`)) <= TOLERANCE));
    assert.equal(car.guidePins("left").idler, "central");

    // The switches of the contact shapes, by phase and part.
    const found = {};
    const put = phase => {
        const { chassis, tracks } = car.record;
        found[`${phase}/chassis`] = chassis.collide;
        for (const [path, value] of tracks.flatMap((t, i) => leaves(`${phase}/tracks/${i}`, t)))
            if (path.endsWith("/collide")) found[path.slice(0, -8)] = value;
    };
    const { CHASSIS, SPROCKET_LEFT, IDLER_RIGHT, WHEELS_RIGHT, SHOES_LEFT, ROLLERS_LEFT, ALL } = flags;
    car.enableCollision(CHASSIS | SPROCKET_LEFT | IDLER_RIGHT | WHEELS_RIGHT | SHOES_LEFT | ROLLERS_LEFT);
    put("A");
    car.enableCollision(ALL);
    put("B0");
    ["sprocket", "idlerWheel", "roadWheel", "roller", "shoe"].forEach((part, i) => {
        car.setCollide(part, false);
        put(`B${i + 1}`);
    });
    for (const { key, value } of rows(c, "collide")) assert.equal(String(found[key]), value, key);
    car.setChassisVehicleCollide(true);
    assert.equal(car.record.chassisVehicleCollide, c === 0 ? query(0, "ChassisShoe1") : true);
    car.setChassisVehicleCollide(false);
    assert.equal(car.record.chassisVehicleCollide, false);
    car.setCollide("chassis", false);
    assert.equal(car.record.chassis.collide, false);
}

let lines = 0;
const moved = await createTrackedVehicleRecord(wasm, input(1));
for (const [c, car] of [[0, m113], [1, moved]]) {
    const joints = car.constraintViolations().flatMap(g => g.joints);
    const numbers = rows(c, "viol").map(r => JSON.parse(r.value)).filter(t => /^\s+[-\d]/.test(t));
    assert.equal(numbers.length, joints.length);
    numbers.forEach((t, i) => assert.ok(logged(joints[i].violations, t), t));
    lines += numbers.length;
}
assert.equal(lines, 52);
// The joints of a distance idler and of a suspension with a rotational damper, with bodies out of place.
for (const [c, part] of [[5, "idler"], [6, "suspension"]]) {
    const [track] = input(c).tracks;
    const item = c === 5 ? track.idler : track.suspensions[0];
    const joints = [...item.part.components.joints, ...item.wheel.part.components.joints];
    joints.forEach((joint, i) => { joint.violations = rows(c, "moved").filter(r => r.key.split("/")[1] === String(i))
        .map(r => Number(r.value)); });
    const car = await createTrackedVehicleRecord(wasm, { tracks: [track, track] });
    const got = car.constraintViolations().find(g => g.part === part).joints.filter(j => !j.name.endsWith("_tensioner"));
    const text = rows(c, "viol").map(r => JSON.parse(r.value));
    got.forEach((j, i) => assert.ok(logged(j.violations, text[2 * i + 1]), j.name));
    assert.equal(2 * got.length, text.length);
}
assert.deepEqual(marder.constraintViolations().slice(0, 3).map(g => [g.side, g.part, g.index]),
    [["left", "sprocket", 0], ["left", "idler", 0], ["left", "suspension", 0]]);

// Output databases and their times.
const outputs = (car, c) => {
    const at = Object.fromEntries(rows(c, "step").map(r => [r.key, Number(r.value)]));
    let frame = 0;
    for (let i = 1; at[`${i}/time`] !== undefined; i++) {
        assert.equal(car.outputDue(at[`${i}/time`]), at[`${i}/frame`] > frame ? frame : null);
        frame = at[`${i}/frame`];
        assert.equal(car.record.output.next, at[`${i}/next`]);
    }
    const files = rows(c, "file").filter(r => r.key.endsWith("/frames")).map(r => r.key.slice(0, -7));
    assert.deepEqual(car.outputTargets().map(t => t.file).sort(), files);
};
moved.setOutput({ format: "ascii", dir: "a", name: "run", step: 1e-3 });
moved.setTrackAssemblyOutput("left", true, quirks);
moved.setDrivelineOutput(true);
moved.setChassisOutput(true);
outputs(moved, 1);
marder.setOutput({ format: "ascii", mode: "series", dir: "b", name: "tank", step: 5e-4 });
marder.setTrackAssemblyOutput("right", true, quirks);
outputs(marder, 2);
moved.setTrackAssemblyOutput("left", true);
assert.equal(moved.outputTargets().filter(t => t.file.includes("_shoe_")).length, 63);

// The compiled checkpoint holds road wheels twice and shoe 0 for every shoe.
const text = rows(1, "check").map(r => `${r.value}\n`).join("");
const numbers = t => t.trim().split(/\s+/).slice(1).map(Number);
assert.deepEqual(numbers(moved.readCheckpoint(text, quirks).text), numbers(text));
assert.equal(moved.checkpointParts(quirks).length - moved.checkpointParts().length, 10);
assert.throws(() => moved.readCheckpoint(text), RangeError);

// Refused input leaves the record as it was.
const kept = moved.record;
for (const bad of [() => moved.setCollide("idler", true), () => moved.setCollide("suspension", true),
    () => moved.setVisualization("wheel", "mesh"), () => moved.setVisualization("shoe", "solid"),
    () => moved.track("front"), () => moved.enableCollision(-1), () => moved.setTrackAssemblyOutput("left", 1),
    () => moved.setName("x".repeat(2000)), () => moved.setOutput({ format: "ascii", name: "run", step: -1 })])
    assert.throws(bad, RangeError);
assert.deepEqual(moved.record, kept);
moved.removeTrackShoes("left");
assert.equal(moved.trackLength("left"), 0);
moved.setName("tank");
assert.equal(moved.name, "tank");
for (const bad of [{ tracks: [] }, { tracks: [fresh.tracks[0]] }, { ...fresh, wheels: 1 }, { name: "x".repeat(1 << 20) }])
    await assert.rejects(createTrackedVehicleRecord(wasm, bad), RangeError);

// The records of installed tracks: every C++ row that does not depend on the objects of the run or on the settings. The
// force functors of the two vehicles export nothing in C++. The compiled Marder has
// shaft brakes whatever SetBrakeType asks.
const models = await createVehicleModels(wasm);
const system = await createSystem(wasm);
const skip = (c, path) => /\/(id|output|collide|functor)$|\/assets\/|\/shown|\/violations\//.test(path) ||
    // C++ adds the offset of the two connectors of a double-pin shoe to the wrong moment, see tracked_record.rs.
    (c === 3 && path.includes("/bodies/1/moments/"));
let installed = 0, count = 0;
const namesOf = t => ({ assembly: t.part.name, sprocket: t.sprocket.name, brake: t.brake.name, idler: t.idler.part.name,
    idlerWheel: t.idler.wheel.part.name, suspensions: t.suspensions.map(s => s.part.name),
    roadWheels: t.suspensions.map(s => s.wheel.part.name), rollers: (t.rollers ?? []).map(r => r.part.name),
    shoe: t.shoes[0].part.name.replace("0", "{}"), chassisBody: t.sprocket.components.joints[0].body1.name });
const check = (c, record, track) => {
    const found = new Map(leaves("", record));
    for (const [path, want] of leaves("", track)) {
        if (skip(c, path)) continue;
        assert.ok(found.has(path), path);
        installed = Math.max(installed, difference(path, found.get(path), want, INSTALLED));
        count++;
    }
};
const placed = { position: [1.5, -2, 0.75], rotation: [Math.cos(0.2), 0, 0, Math.sin(0.2)] };
for (const [c, name, options] of [[0, "M113", placed], [2, "Marder", quirks],
    [3, "M113", { ...placed, trackShoe: "doublePin" }], [4, "M113", { ...placed, trackShoe: "bandBushing" }]]) {
    const { tracks } = input(c);
    const names = [0, 1].map(i => namesOf(tracks[i] ?? tracks[0]));
    const record = models.trackedModelRecord(name, options, names);
    if (c === 0) {
        // The shapes of the chassis change nothing in the records of the tracks but the identifiers of new objects.
        const values = r => JSON.stringify(r, (key, v) => /^(id|body[12]id)$/.test(key) ? undefined : v);
        const chassisHulls = readFileSync(
            new URL("../../data/vehicle/M113/meshes/Chassis_Hulls.obj", import.meta.url), "utf8");
        const shaped = { ...options, chassisCollision: "hulls", chassisHulls };
        assert.equal(values(models.trackedModelRecord(name, shaped, names)), values(record));
    }
    tracks.forEach((t, i) => check(c, record[i], t));
    assert.throws(() => models.trackedModelRecord(name, options, names.slice(1)), RangeError);
    assert.throws(() => models.trackedModelRecord(name, options, [names[0], { ...names[1], roadWheels: [] }]), RangeError);
    assert.throws(() => models.trackedModelRecord(name, options, [names[0], { ...names[1], wheel: "" }]), RangeError);
}
// The rigs with a distance idler and with rotational dampers.
const data = path => readFileSync(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const catalog = (text, parts = {}) => {
    for (const [, name] of text.matchAll(/"(?:Input File|Idler Wheel Input File|Road Wheel Input File)"\s*:\s*"([^"]+)"/g))
        if (!(name in parts)) catalog(parts[name] = data(name), parts);
    return parts;
};
for (const [c, file] of [[5, "M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json"],
    [6, "../../rust/tests/track-rig-rotational.json"]]) {
    const [track] = input(c).tracks, json = data(file), parts = catalog(json), names = namesOf(track);
    const record = system.trackRigRecord(json, parts, names);
    check(c, record, track);
    assert.equal(record.idler.part.components.joints.length, track.idler.part.components.joints.length);
    assert.throws(() => system.trackRigRecord(json, parts, { ...names, suspensions: [] }), RangeError);
    assert.throws(() => system.trackRigRecord(json, {}, names), RangeError);
}

// The largest texts (1 MiB, filled with spaces) and one byte more, which leaves the input as it is.
{
    const { instance: { exports: raw } } = await WebAssembly.instantiate(wasm);
    const names = namesOf(input(5).tracks[0]);
    const json = data("M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json");
    const files = [json, ...Object.entries(catalog(json)).flat()].join("\0");
    const m113Names = JSON.stringify([0, 1].map(i => namesOf(input(0).tracks[i])));
    for (const [call, head, tail] of [[raw.track_rig_record, JSON.stringify(names), `\u0001${files}`],
        [raw.vehicle_model_tracked_record, `M113\u0001${m113Names}`, ""]]) {
        const run = size => {
            const bytes = new TextEncoder().encode(head + " ".repeat(size - new TextEncoder().encode(head + tail).length) + tail);
            const at = raw.input_buffer(bytes.length) >>> 0;
            new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
            const n = call();
            const kept = new Uint8Array(raw.memory.buffer, at, bytes.length).every((b, i) => b === bytes[i]);
            return [n, kept];
        };
        assert.deepEqual(run(2 ** 20 + 1), [-1, true]);
        assert.ok(run(2 ** 20)[0] > 0);
    }
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength} bytes`);
}
// A record writes every field that its text leaves out: the largest accepted message (2^18 values, an object counting for
// 16) of each kind, in calls after each other, and one body more.
{
    const { instance: { exports: raw } } = await WebAssembly.instantiate(wasm);
    const run = (kind, record, op, args = []) => {
        const bytes = new TextEncoder().encode(JSON.stringify({ kind, record, op, args }));
        const at = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
        return raw.vehicle_record();
    };
    const weight = v => Array.isArray(v) ? 1 + v.reduce((n, x) => n + weight(x), 0) :
        v !== null && typeof v === "object" ? 16 + Object.values(v).reduce((n, x) => n + weight(x), 0) : 1;
    // Lists of `item` in shoes or brakes, as many as fit, with `more` items above the limit.
    const full = (kind, key, item, op, more) => {
        const part = () => ({ output: true, components: { [key]: [] } });
        const hosts = Array.from({ length: 40 }, part);
        const record = kind === "tracked" ?
            { tracks: [0, 1].map(i => ({ part: { output: true }, suspensions: [{}],
                shoes: hosts.filter((_, k) => k % 2 === i).map(p => ({ part: p })) })), output: { format: "ascii", name: "run" } } :
            { chassis: {}, axles: hosts.slice(20).map((p, k) => ({ brakes: [hosts[k], p], wheels: [{}, {}] })), output: { format: "ascii", name: "run" } };
        const room = 2 ** 18 - weight({ kind, record, op, args: [] });
        const count = Math.floor(room / weight(item)) + more;
        for (let i = 0; i < count; i++) hosts[i % 40].components[key].push(item);
        return run(kind, record, op);
    };
    for (const [key, item] of [["bodies", {}], ["springs", {}], ["joints", {}], ["springs", { functor: Array(100).fill(0) }],
        ["bodies", { assets: { primitives: [{}, {}, {}, {}] } }]]) {
        for (const [kind, op] of [["tracked", "read"], ["tracked", "outputTargets"], ["vehicle", "outputTargets"]]) {
            assert.ok(full(kind, key, item, op, 0) > 0, `${kind} ${key} ${op}`);
            assert.equal(full(kind, key, item, op, 1), 0, `${kind} ${key} ${op}`);
        }
    }
    const memory = raw.memory.buffer.byteLength / 2 ** 20;
    assert.ok(memory < 96, `${memory} MiB`);
    console.log(`Largest records: ${memory} MiB`);
}
console.log(`Tracked records: export error ${exported}, ${count} values of installed tracks, error ${installed}`);
