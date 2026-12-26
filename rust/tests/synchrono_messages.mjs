// Every SynMessage class through Wasm: the C++ buffers of synchrono-messages.sh are decoded
// to plain objects and written again. The bytes must equal the C++ bytes and the
// decoded fields must equal the values that the C++ factory read.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSynFlatBuffersManager, createSynMessages } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const hex = (await readFile(new URL("synchrono-messages.hex", import.meta.url), "utf8")).trim().split("\n");
const rows = (await readFile(new URL("synchrono-messages.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));
const codec = await createSynMessages(wasm);

const pose = p => [...p.pos, ...p.rot, ...p.pos_dt, ...p.rot_dt, ...p.pos_dt2, ...p.rot_dt2];
const poses = list => list.flatMap(pose);
const spat = s => [s.time, s.lanes.length, ...s.lanes.flat()];
const map = m => [m.time, m.intersections.length, ...m.intersections.flatMap(approaches => [
    approaches.length, ...approaches.flatMap(a => [a.time, a.lanes.length,
        ...a.lanes.flatMap(l => [l.width, l.control_points.length, ...l.control_points.flat()])])])];
const keys = (...k) => k.flat();
// The token list of dump() in synchrono-messages.sh.
function tokens(e) {
    const head = [e.type, ...keys(e.source, e.destination)];
    switch (e.type) {
        case "wheeled_state": return [...head, e.time, e.wheels.length, ...pose(e.chassis), ...poses(e.wheels)];
        case "tracked_state": {
            const lists = [e.track_shoes, e.sprockets, e.idlers, e.road_wheels];
            return [...head, e.time, ...lists.map(l => l.length), ...pose(e.chassis), ...lists.flatMap(poses)];
        }
        case "copter_state": return [...head, e.time, e.propellers.length, ...pose(e.chassis), ...poses(e.propellers)];
        case "wheeled_description":
            return [...head, e.json, e.chassis_vis_file, e.wheel_vis_file, e.tire_vis_file, e.num_wheels];
        case "tracked_description":
            return [...head, e.json, e.chassis_vis_file, e.track_shoe_vis_file, e.left_sprocket_vis_file,
                e.right_sprocket_vis_file, e.left_idler_vis_file, e.right_idler_vis_file,
                e.left_road_wheel_vis_file, e.right_road_wheel_vis_file, e.num_track_shoes, e.num_sprockets,
                e.num_idlers, e.num_road_wheels];
        case "copter_description": return [...head, e.chassis_vis_file, e.propeller_vis_file, e.num_props];
        case "scm": return [...head, e.time, e.nodes.length, ...e.nodes.flat()];
        case "spat": return [...head, ...spat(e)];
        case "map": return [...head, ...map(e)];
        case "environment":
            return [...head, ...keys(e.map.source, e.map.destination), ...map(e.map.state),
                ...keys(e.spat.source, e.spat.destination), ...spat(e.spat.state)];
        case "simulation": return [...head, e.quit ? 1 : 0];
        default: assert.fail(e.type);
    }
}
const same = (a, b) => a.length === b.length && a.every((x, i) =>
    typeof x === "string" && Number.isNaN(Number(x)) ? x === b[i] : Number(x) === Number(b[i]));

let compared = 0, exact = 0;
for (const line of hex) {
    const [name, text] = line.split(" ");
    const bytes = Uint8Array.from(Buffer.from(text, "hex"));
    const expected = rows.filter(r => r[0] === name);
    if (expected[0][2] === "error") {
        // The rows record SynMessageFactory, which throws for a top-level approach.
        assert.throws(() => codec.decode(bytes, { compiledQuirks: true }), name);
        assert.deepEqual(Buffer.from(codec.encode(codec.decode(bytes))), Buffer.from(bytes), name);
        ++exact;
        continue;
    }
    const messages = codec.decode(bytes);
    if (expected[0][2] === "empty") assert.equal(messages.length, 0, name);
    else {
        assert.equal(messages.length, expected.length, name);
        messages.forEach((m, i) => { assert.ok(same(tokens(m), expected[i].slice(2)), `${name}[${i}]`); ++compared; });
    }
    const again = codec.encode(messages);
    if (name.startsWith("deadbytes")) {
        assert.ok(again.length < bytes.length);
        assert.deepEqual(codec.decode(again), messages);
    } else {
        assert.deepEqual(Buffer.from(again), Buffer.from(bytes), name);
        ++exact;
    }
}
assert.equal(compared, 26);
assert.equal(exact, 24);
assert.throws(() => codec.decode(new Uint8Array(3)));
assert.throws(() => codec.encode([{ type: "unknown", source: [0, 0], destination: [0, 0] }]));
// SynFlatBuffersManager against synchrono-manager.hex: GetSize and ToMessageBuffer of one
// C++ manager, constructed, reset, finished with and without the size prefix, with the
// constructor's dead bytes and after a second Finish without Reset (synchrono_messages.rs).
const bytesOf = h => Uint8Array.from(Buffer.from(h, "hex"));
const named = Object.fromEntries(hex.map(l => l.split(" ")).map(([n, h]) => [n, bytesOf(h)]));
const first = codec.decode(named.deadbytes_first_buffer)[0];
const scm = codec.decode(named.batch)[1];
assert.equal(scm.type, "scm");
const states = (await readFile(new URL("synchrono-manager.hex", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(" "));
assert.equal(states.length, 10);
let state = 0;
const expectState = m => {
    const [name, size, h] = states[state++];
    assert.equal(m.size, Number(size), name);
    assert.deepEqual(m.toMessageBuffer(), h === "-" ? new Uint8Array(0) : bytesOf(h), name);
};
let fbm = await createSynFlatBuffersManager(wasm);
expectState(fbm);
fbm.reset();
expectState(fbm);
fbm.addMessage(first);
fbm.addMessage(scm);
assert.deepEqual(fbm.flatBufferMessages, [first, scm]);
expectState(fbm);
fbm.finish(true);
expectState(fbm);
fbm.reset();
fbm.addMessage(first);
fbm.addMessage(scm);
fbm.finish(false);
expectState(fbm);
fbm = await createSynFlatBuffersManager(wasm);
fbm.addMessage(first);
fbm.addMessage(scm);
fbm.finish();
expectState(fbm);
fbm = await createSynFlatBuffersManager(wasm);
fbm.reset();
fbm.addMessage(first);
fbm.finish();
expectState(fbm);
fbm.addMessage(scm);
fbm.finish();
expectState(fbm);
assert.deepEqual(fbm.processBuffer(fbm.toMessageBuffer()), [first, scm]);
assert.throws(() => fbm.processBuffer(new Uint8Array(3)), RangeError);
assert.throws(() => fbm.addMessage({ type: "unknown" }), RangeError);
assert.throws(() => fbm.finish("yes"));
assert.deepEqual(fbm.messages, [first, scm]);
assert.equal(fbm.flatBufferMessages.length, 2);
// GetMessageType against synchrono-message-types.txt (compiled factory: the
// top-level approach throws), and SynMessageMap.
const types = (await readFile(new URL("synchrono-message-types.txt", import.meta.url), "utf8")).trim().split("\n");
assert.equal(types.length, hex.length);
for (const [k, line] of types.entries()) {
    const [name, ...expected] = line.split(" ");
    const [caseName, h] = hex[k].split(" ");
    assert.equal(name, caseName);
    let got;
    try {
        got = codec.decode(bytesOf(h), { compiledQuirks: true }).map(m => String(codec.messageType(m)));
    } catch {
        got = ["error"];
    }
    assert.deepEqual(got, expected, name);
}
assert.equal(codec.messageType(codec.decode(named.approach_toplevel)[0]), 6);
// The constructor and SetMessageType of a SynSimulationMessage with the quit flag (synchrono-message-type.sh).
const stop = { type: "simulation", source: [1, 2], destination: [3, 4], quit: true };
const typed = codec.typedMessage(stop);
const typeRows = (await readFile(new URL("synchrono-message-type.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(typeRows.length, 9);
for (const [set, get] of typeRows.map(l => l.split(",").map(Number))) {
    if (set >= 0) typed.setMessageType(set);
    assert.equal(typed.getMessageType(), get);
    assert.equal(typed.quit(), get === 7 ? true : null);
}
for (const bad of [8, -1, 0.5]) assert.throws(() => typed.setMessageType(bad), RangeError);
assert.equal(typed.getMessageType(), 7);
assert.equal(codec.typedMessage(stop, { decoded: true }).quit(), true);
assert.throws(() => codec.typedMessage({ type: "nothing" }), RangeError);
assert.throws(() => codec.messageType({ type: "nothing" }), RangeError);
const batchMap = codec.decodeMap(named.batch);
const batch = codec.decode(named.batch);
assert.deepEqual(Object.keys(batchMap).sort(), [...new Set(batch.map(m => String(m.source[0])))].sort());
assert.deepEqual(batchMap[batch[0].source[0]][batch[0].source[1]], batch.findLast(m => m.source.join() === batch[0].source.join()));
assert.throws(() => codec.decodeMap(named.approach_toplevel, { compiledQuirks: true }));
// SetZombieVisualizationFilesFromJSON against the last two rows of synchrono-manager.hex.
const wheeledJson = `{"Name": "SUV", "Type": "Vehicle", "Template": "WheeledVehicle",
  "Zombie": {"Chassis Visualization File": "Nissan_Patrol/suv_chassis.obj",
    "Wheel Visualization File": "Nissan_Patrol/suv_rim.obj", "Tire Visualization File": "Nissan_Patrol/suv_tire.obj",
    "Number of Wheels": 4}}`;
const trackedJson = `{"Name": "M113", "Type": "Vehicle", "Template": "TrackedVehicle",
  "Zombie": {"Chassis Visualization File": "M113/meshes/Chassis.obj",
    "Track Shoe Visualization File": "M113/meshes/TrackShoeSinglePin.obj",
    "Left Sprocket Visualization File": "M113/meshes/SprocketSinglePin_L.obj",
    "Right Sprocket Visualization File": "M113/meshes/SprocketSinglePin_R.obj",
    "Left Idler Visualization File": "M113/meshes/Idler_L.obj", "Right Idler Visualization File": "M113/meshes/Idler_R.obj",
    "Left Road Wheel Visualization File": "M113/meshes/Roller_L.obj",
    "Right Road Wheel Visualization File": "M113/meshes/Roller_R.obj",
    "Number of Track Shoes": 127, "Number of Sprockets": 2, "Number of Idlers": 2, "Number of Road Wheels": 10}}`;
const blankWheeled = { source: [1, 2], destination: [-1, -1], type: "wheeled_description", json: "", chassis_vis_file: "", wheel_vis_file: "", tire_vis_file: "", num_wheels: 0 };
const blankTracked = { source: [1, 2], destination: [-1, -1], type: "tracked_description", json: "", chassis_vis_file: "", track_shoe_vis_file: "",
    left_sprocket_vis_file: "", right_sprocket_vis_file: "", left_idler_vis_file: "", right_idler_vis_file: "", left_road_wheel_vis_file: "",
    right_road_wheel_vis_file: "", num_track_shoes: 0, num_sprockets: 0, num_idlers: 0, num_road_wheels: 0 };
for (const [k, [blank, text]] of [[blankWheeled, wheeledJson], [blankTracked, trackedJson]].entries()) {
    const filled = codec.zombieFilesFromJson(blank, text);
    const [name, size, h] = states[8 + k];
    const ours = codec.encode([filled]);
    assert.equal(ours.length, Number(size), name);
    assert.deepEqual(ours, bytesOf(h), name);
}
assert.throws(() => codec.zombieFilesFromJson(blankWheeled, trackedJson), RangeError);
assert.throws(() => codec.zombieFilesFromJson(blankTracked, "{"), RangeError);
// SynWheeledVehicleStateMessage(): time 0, the default pose, no wheels.
const origin = { pos: [0, 0, 0], rot: [1, 0, 0, 0], pos_dt: [0, 0, 0], rot_dt: [0, 0, 0, 0], pos_dt2: [0, 0, 0], rot_dt2: [0, 0, 0, 0] };
const defaultState = { source: [1, 2], destination: [-1, -1], type: "wheeled_state", time: 0, chassis: origin, wheels: [] };
assert.deepEqual(codec.decode(codec.encode([defaultState])), [defaultState]);
console.log("synchrono messages ok", compared, exact);
