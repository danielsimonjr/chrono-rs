// The log of the track test rig driver through Wasm: the same text as track_rig_log.rs, the header of
// ChTrackTestRigDriver::LogInit and the lines of Log of the real ChTrackTestRigDataDriver (track-rig-log.txt),
// byte for byte. The export refuses a log of more than 262,144 numbers and bad counts.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

let raw;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    raw = result.exports ?? result.instance.exports;
    return result;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("../../data/vehicle/M113/test_rig/TTR_inputs.dat", import.meta.url), "utf8");
const expected = await readFile(new URL("track-rig-log.txt", import.meta.url), "utf8");
const times = [0, 0.01, 0.02, 0.0213, 0.05, 0.1234567, 0.4, 1, 2.5, 5, 5.02, 7];
const { header, lines } = world.trackRigLog(table, 5, 0.02, times);
assert.equal(header + lines.join(""), expected);
assert.equal(lines.length, times.length);

// Rejections: no post, more posts than the table has columns (ChTrackTestRigDataDriver::Initialize then reads
// an empty table and dereferences its first row), no time, a fractional count, and more
// than 4,096 times. The log holds at most 262,144 numbers: 4,096 times of 62 posts (time, posts and throttle:
// exactly 262,144) are accepted, 4,096 times of 63 posts are refused.
assert.throws(() => world.trackRigLog(table, 0, 0.02, times));
assert.throws(() => world.trackRigLog(table, 6, 0.02, times));
assert.throws(() => world.trackRigLog(table, 5, 0.02, []));
assert.throws(() => world.trackRigLog(table, 5.5, 0.02, times));
const wide = posts => [0, 1].map(t => [t, ...Array(posts).fill(0.5 * t), 0.25].join(" ")).join("\n") + "\n";
assert.throws(() => world.trackRigLog(wide(1), 1, 0, Array(4097).fill(0.5)));
const many = world.trackRigLog(wide(62), 62, 0, Array(4096).fill(0.5));
assert.equal(many.lines.length, 4096);
assert.equal(many.lines[0].split("\t").length, 64);
assert.throws(() => world.trackRigLog(wide(63), 63, 0, Array(4096).fill(0.5)));
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes <= 96 << 20, `${bytes >> 20} MiB`);
console.log(`track rig log: ${lines.length} lines, memory ${bytes}`);
