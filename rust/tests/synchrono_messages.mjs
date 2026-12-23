// Every SynMessage class through Wasm: the C++ buffers of synchrono-messages.sh are decoded
// to plain objects and written again. The bytes must equal the C++ bytes and the
// decoded fields must equal the values that the C++ factory read.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSynMessages } from "../web/chrono.mjs";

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
console.log("synchrono messages ok", compared, exact);
