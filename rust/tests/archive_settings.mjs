import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemSettingsArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const load = text => loadSystemSettingsArchive(source, text);
const names = ["ADMM", "APGD", "BB", "PJacobi", "PSOR"];
for (const [id, name] of names.entries()) {
    const file = `archive-settings-${id}.json`;
    const text = await read(file);
    const original = JSON.parse(text);
    const doc = await load(text);
    const solver = JSON.parse(doc.solverJson()).solver;
    const hht = JSON.parse(doc.timestepperJson()).timestepper;
    assert.deepEqual(solver, original.sys.solver);
    assert.deepEqual(hht, original.timestepper);
    assert.equal(solver._type, "ChSolver" + name);
    assert.equal(solver.m_max_iterations, 17 + id);
    assert.equal(hht.max_iters, 6 + id);
    assert.equal(original.solver_ref._reference_ID, solver._object_ID);
    assert.equal(original.timestepper_ref._reference_ID, hht._object_ID);

    const before = doc.toJson();
    assert.throws(() => doc.setSolver(JSON.stringify({ solver: { ...solver, _object_ID: 1 } })));
    assert.throws(() => doc.setSolver(JSON.stringify({ solver: { ...solver, m_max_iterations: -1 } })));
    assert.throws(() => doc.setTimestepper(JSON.stringify({ timestepper: { ...hht, alpha: 0 } })));
    assert.equal(doc.toJson(), before);

    solver.m_max_iterations += 10;
    hht.max_iters += 3;
    doc.setSolver(JSON.stringify({ solver }));
    doc.setTimestepper(JSON.stringify({ timestepper: hht }));
    const edited = doc.toJson();
    original.sys.solver = solver;
    original.timestepper = hht;
    assert.deepEqual(JSON.parse(edited), original);
    assert.equal((await load(edited)).toJson(), edited);
    const executable = loadSystemArchive(source, JSON.stringify({ sys: original.sys }));
    if (id !== 3) (await executable).step(1 / 128);
    else await assert.rejects(executable);
    if (process.argv[3]) await writeFile(join(process.argv[3], file), edited);

    const invalid = patch => assert.rejects(load(JSON.stringify({ ...original, ...patch })));
    await invalid({ solver_ref: original.timestepper_ref });
    await invalid({ timestepper: undefined });
    await invalid({ timestepper: { ...hht, _object_ID: solver._object_ID } });
    await invalid({ sys: { ...original.sys, timestepper: hht }, timestepper: undefined });
}
const plain = await load(await read("core-archive-3.json"));
assert.equal(plain.timestepperJson(), null);
await loadSystemArchive(source, plain.toJson());
await assert.rejects(load(await read("core-resume-3.json")));
// Reject malformed UTF-16 before TextEncoder can silently insert U+FFFD.
await assert.rejects(load(plain.toJson().replace("_obj_1", "\ud800")));
