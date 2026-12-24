// Replay C++ checkpoints and export two generations for ChArchiveInJSON.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";
import { checkSeries } from "./common/archive_restart.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "archive-anchor-restart.csv");
await checkSeries(source, read, output, csv, "archive-anchor", "archive-anchor-restart");

// The tilted ramp motor has passed a full negative turn and its COM has
// substantial velocity. Neither the turn count nor the orbit can be reset.
const raw = await read("archive-anchor-restart-1.json");
const scene = await loadSystemCheckpoint(source, raw);
const initial = scene.state();
assert.ok(Math.hypot(...initial.bodies[0].velocity) > 7);
for (const change of [
    ({ bodies }) => { bodies[0].m_csys_dt.pos.y = 0; },
    ({ bodies }) => { bodies[0].m_csys_dt.pos.x = .125; },
    ({ bodies }) => { bodies[0].m_csys.pos.x += .125; },
    ({ links }) => { links[0].m_frame1.m_csys.pos.x *= 2; },
    ({ links }) => { links[0].mrot += 2 * Math.PI; },
    ({ links }) => { links[0].rot_offset = .125; },
]) {
    const doc = JSON.parse(raw);
    change(doc.sys.assembly);
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)), RangeError);
}
assert.deepEqual(scene.state(), initial);
const current = await loadSystemArchive(source, await read("archive-anchor-3.json"));
current.step(.5);
assert.throws(() => current.checkpointJson(), RangeError);
