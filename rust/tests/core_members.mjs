import assert from "node:assert/strict";
import {readFile, writeFile} from "node:fs/promises";
import {loadSystemArchive, loadSystemCheckpoint} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const source = await read("core-archive-0.json");
const archive = await loadSystemArchive(module, source);
const motor = archive.motors[0];
const ids = [...archive.bodyIds, motor.id];
assert.deepEqual(archive.bodyIds, [motor.first, motor.second]);
const rows = (await read("core-members.csv")).trim().split("\n");
assert.equal(rows.length, ids.length);
for (const [i, id] of ids.entries()) {
    const [type, name, before, after] = rows[i].split(",");
    assert.deepEqual(archive.item(id), {type, name, tag: Number(before)});
    archive.setTag(id, Number(after));
    assert.deepEqual(archive.item(id), {type, name, tag: Number(after)});
}
const text = archive.toJson();
if (process.argv[3]) await writeFile(process.argv[3], text);
const copy = await loadSystemArchive(module, text);
const dt = 1 / 128;
const initial = (await loadSystemArchive(module, source)).step(dt);
assert.deepEqual(archive.step(dt), initial);
const live = await loadSystemCheckpoint(module, archive.checkpointJson());
for (const next of [copy, live]) {
    assert.deepEqual(next.motors, archive.motors);
    for (const id of ids) assert.deepEqual(next.item(id), archive.item(id));
}
assert.throws(() => live.setTag(motor.id, 12), RangeError);
for (const id of [0, -1, NaN, motor.functionId, 2 ** 32 + motor.id]) {
    assert.throws(() => archive.item(id), RangeError);
    assert.throws(() => archive.setTag(id, 12), RangeError);
}
for (const tag of [null, true, "1", .25, NaN, Infinity, -(2 ** 31) - 1, 2 ** 31]) {
    assert.throws(() => archive.setTag(motor.id, tag), RangeError);
}
assert.equal(archive.toJson(), text);
assert.deepEqual(archive.state(), initial);
archive.setTag(motor.id, -1);
assert.equal(archive.state().time, 0);
assert.equal(archive.item(motor.id).tag, -1);

const obj = JSON.parse(source);
obj.sys.assembly.bodies[0].m_name = "roue Ω";
const named = await loadSystemArchive(module, JSON.stringify(obj));
assert.equal(named.item(ids[0]).name, "roue Ω");
