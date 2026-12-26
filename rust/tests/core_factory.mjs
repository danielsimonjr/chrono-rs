import assert from "node:assert/strict";
import {readFile, writeFile} from "node:fs/promises";
import {createArchiveRegistry, loadSequenceArchive} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const registry = await createArchiveRegistry(module);
const rows = (await read("core-factory.csv")).trim().split("\n");
assert.equal(rows.length, registry.classes.length);
rows.forEach((row, i) => {
    const [name, version, ...traits] = row.split(",");
    const entry = registry.classes[i];
    assert.ok(Object.isFrozen(entry));
    assert.equal(entry.name, name);
    assert.equal(registry.get(name), entry);
    assert.equal(registry.get(name, Number(version)), entry);
    assert.equal(registry.get(name, Number(version) + 1), null);
    assert.equal(entry.version, Number(version));
    assert.deepEqual([entry.polymorphic, entry.defaultConstructible, entry.isAbstract,
        entry.archiveInConstructor, entry.archiveIn, entry.archiveOutConstructor,
        entry.archiveOut, entry.getTag, entry.setTag,
        entry.archiveContainerName], traits.map(t => t === "1"));
});
for (const name of ["ChFunction", "chbody", "ChBody\0", "chrono::ChBody"]) {
    assert.equal(registry.get(name), null);
}
for (const version of [null, -1, 1.5, NaN, "0", 2 ** 32]) {
    assert.throws(() => registry.get("ChBody", version), RangeError);
}

const json = await read("core-factory.json");
const uses = registry.inspect(json);
assert.deepEqual(uses, [
    {class: registry.get("ChFunctionRamp"), definitions: 1, references: 1},
    {class: registry.get("ChFunctionSequence"), definitions: 0, references: 0},
]);
const archive = await loadSequenceArchive(module, json);
const snapshot = archive.toJson();
if (process.argv[3]) await writeFile(process.argv[3], snapshot);
assert.deepEqual(registry.inspect(snapshot), uses);
assert.deepEqual(archive.functionIds, [archive.rampIds[0], archive.rampIds[0]]);
const samples = (await read("core-factory-samples.csv")).trim().split("\n");
assert.equal(samples.length, 10);
for (let phase = 0; phase < 2; phase++) {
    if (phase) {
        archive.setRampSlope(archive.rampIds[0], 3);
        archive.setup();
    }
    for (const row of samples.slice(phase * 5, phase * 5 + 5)) {
        const [stage, t, value, rate] = row.split(",").map(Number);
        assert.equal(stage, phase);
        assert.deepEqual(Array.from(archive.sample(t)).slice(0, 2), [value, rate]);
    }
}
const system = registry.inspect(await read("core-archive-0.json"));
assert.deepEqual(system.find(e => e.class.name === "ChBody"),
    {class: registry.get("ChBody"), definitions: 2, references: 2});
assert.ok(system.some(e => e.class.name === "ChSolverPSOR"));
assert.ok(registry.inspect(await read("sequence-xyz.json"))
    .some(e => e.class.name === "ChFunctionPositionXYZFunctions"));
for (const edit of [
    (def, ref) => ref._reference_ID++,
    (def, ref) => ref._type = "ChBody",
    def => def._version_ChFunctionRamp++,
    def => def._type = "ChLinkMate",
    def => def._type = "ChUnknown",
    def => delete def._object_ID,
]) {
    const obj = JSON.parse(json);
    edit(...obj.sequence.m_functions.map(node => node.fx));
    assert.throws(() => registry.inspect(JSON.stringify(obj)), RangeError);
}
for (const bad of [null, {}, "", "{}", "[", "\ud800"]) {
    assert.throws(() => registry.inspect(bad), RangeError);
}
assert.deepEqual(registry.inspect(json), uses);

const seen = new Set();
for (const file of ["archive-profiles-0", "archive-profiles-5", "archive-loads-1", "archive-spring-2", "archive-tsda-1", "archive-smc-1", "archive-auxref-1", "archive-marker-1", "archive-revolute-2", "archive-lock-2", "archive-slider-2", "archive-spherical-2", "archive-torque-1", "sequence-xyz",
    "sequence-edit", "sequence-fillet", "solver-archive-1", "body-easy-archive-0", "body-easy-archive-1",
    "archive-settings-1", "archive-settings-2", "archive-settings-3"]) {
    for (const entry of registry.inspect(await read(file + ".json"))) seen.add(entry.class);
}
assert.deepEqual(seen, new Set(registry.classes));
