import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const rows = (await read("archive-pjacobi.csv")).trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 32);
const dt = 1 / 128;

function compare(state, id, restart, step) {
    const row = rows[12 * id + (restart ? 8 + step - 5 : step - 1)];
    assert.equal(row.length, 32);
    assert.deepEqual(row.slice(0, 4), [id, restart, step, state.time]);
    const data = state.bodies.slice(1).flatMap(body =>
        [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity]);
    data.push(...state.torques);
    assert.equal(data.length, 28);
    data.forEach((x, k) => assert.ok(Math.abs(x - row[4 + k]) < 1e-10,
        `case ${id} restart ${restart} step ${step} field ${k}: ${x} vs ${row[4 + k]}`));
}

for (const id of [0, 1, 2]) {
    const text = await read(`archive-pjacobi-${id}.json`);
    const live = await loadSystemArchive(source, text);
    for (let step = 1; step <= 8; ++step) {
        compare(live.step(dt), id, 0, step);
        if (step !== 4) continue;
        if (id === 2) {
            assert.throws(() => live.checkpointJson());
            continue;
        }
        const saved = live.checkpointJson();
        const file = `archive-pjacobi-resume-${id}.json`;
        if (process.argv[3]) await writeFile(join(process.argv[3], file), saved);
        assert.deepEqual(JSON.parse(saved).sys.solver, JSON.parse(text).sys.solver);
        for (const checkpoint of [await read(file), saved]) {
            await assert.rejects(loadSystemArchive(source, checkpoint));
            const restored = await loadSystemCheckpoint(source, checkpoint);
            assert.equal(restored.state().time, 4 * dt);
            assert.deepEqual(restored.state().torques, [0, 0]);
            assert.throws(() => restored.checkpointJson());
            for (let k = 5; k <= 8; ++k) compare(restored.step(dt), id, 1, k);
            restored.reset();
            compare(restored.step(dt), id, 1, 5);
        }
    }
    live.reset();
    compare(live.step(dt), id, 0, 1);
}

const text = await read("archive-pjacobi-1.json");
const live = await loadSystemArchive(source, text);
assert.ok(Math.abs(live.step(dt).torques[0] - 96) < 1e-10);
const saved = live.checkpointJson();
assert.throws(() => live.step(-dt));
assert.equal(live.checkpointJson(), saved);
const restored = await loadSystemCheckpoint(source, saved);
assert.ok(Math.abs(live.step(2 * dt).torques[0] - restored.step(2 * dt).torques[0]) < 1e-10);
const legacy = await loadSystemArchive(source, text);
for (const torque of [96, 72, 48, 24, 0, -24, -48, -72]) {
    const old = legacy.stepLegacyPJacobi(dt).torques;
    assert.ok(Math.abs(old[0] - torque) < 1e-10 && Math.abs(old[1] - 2 * torque) < 1e-10);
}
for (const patch of [{ m_omega: 2 }, { m_tolerance: .001 }, { m_max_iterations: 50001 }, { solver_type: "PSOR" }]) {
    const obj = JSON.parse(text);
    Object.assign(obj.sys.solver, patch);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
}
for (const file of ["archive-angle-0.json", "archive-anchor-0.json"]) {
    const obj = JSON.parse(await read(file));
    obj.sys.solver = JSON.parse(text).sys.solver;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
}
