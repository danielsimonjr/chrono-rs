// Replay C++ checkpoints and export two generations for ChArchiveInJSON.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";
import { checkSeries } from "./common/archive_restart.mjs";
import { dt } from "./common/archive_angle.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "archive-restart.csv");
await checkSeries(source, read, output, csv, "archive-angle", "archive-restart");

// The previous command is evaluated against the previous rotor pose.
// Replacing either offset by the other kind's recovery rule must fail.
const mixed = await read("archive-restart-2.json");
for (const change of [
    ([angle]) => { angle.rot_offset = angle.mrot; },
    ([angle]) => { angle.mrot += 0.125; },
    ([, speed]) => { speed.rot_offset = 0.125; },
    ([angle]) => { angle.m_func.m_angular_rate *= 2; },
]) {
    const doc = JSON.parse(mixed);
    change(doc.sys.assembly.links);
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)), RangeError);
}

const fast = await loadSystemArchive(source, await read("archive-angle-3.json"));
fast.step(0.5);
assert.throws(() => fast.checkpointJson(), RangeError);
fast.step(dt);
assert.throws(() => fast.checkpointJson(), RangeError);
