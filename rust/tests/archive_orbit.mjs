import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint, loadSystemSettingsArchive } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const rows = (await read("archive-orbit.csv")).trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 88);
const dt = 1 / 128;
function compare(state, id, restart, step) {
    const row = rows[8 * id + 4 * Math.min(id, 6) + (restart ? 8 + step - 5 : step - 1)];
    assert.equal(row.length, 18);
    assert.deepEqual(row.slice(0, 4), [id, restart, step, state.time]);
    const b = state.bodies[1 - id % 2];
    const data = [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity, ...state.torques];
    assert.equal(data.length, 14);
    data.forEach((x, k) => {
        const tolerance = id === 1 && k === 13 ? 1e-8 : 1e-10;
        assert.ok(Math.abs(x - row[4 + k]) < tolerance,
            `case ${id} restart ${restart} step ${step} field ${k}: ${x} vs ${row[4 + k]}`);
    });
}
for (let id = 0; id < 8; id++) {
    const text = await read(`archive-orbit-${id}.json`);
    const original = JSON.parse(text).sys.solver;
    const file = `archive-orbit-resume-${id}.json`;
    const cpp = await read(file);
    const live = await loadSystemArchive(source, text);
    assert.deepEqual(JSON.parse(live.toJson()).sys.solver, original);
    for (let step = 1; step <= 8; ++step) {
        compare(live.step(dt), id, 0, step);
        if (step !== 4) continue;
        if (id >= 6) {
            // A stalled APGD solve leaves excessive velocity and spin errors.
            assert.throws(() => live.checkpointJson());
            await assert.rejects(loadSystemCheckpoint(source, cpp));
            continue;
        }
        const saved = live.checkpointJson();
        if (process.argv[3]) await writeFile(join(process.argv[3], file), saved);
        assert.deepEqual(JSON.parse(saved).sys.solver, original);
        for (const checkpoint of [cpp, saved]) {
            await assert.rejects(loadSystemArchive(source, checkpoint));
            const restored = await loadSystemCheckpoint(source, checkpoint);
            assert.equal(restored.state().time, 4 * dt);
            assert.deepEqual(restored.state().torques, [0]);
            assert.throws(() => restored.checkpointJson());
            for (let k = 5; k <= 8; ++k) compare(restored.step(dt), id, 1, k);
            assert.deepEqual(JSON.parse(restored.checkpointJson()).sys.solver, original);
            restored.reset();
            compare(restored.step(dt), id, 1, 5);
        }
    }
    live.reset();
    compare(live.step(dt), id, 0, 1);
}
for (const [id, patch] of [[0, { n_armijo: 1001 }], [2, { rho_b: 0 }], [4, { m_max_iterations: 10001 }]]) {
    const obj = JSON.parse(await read(`archive-orbit-${id}.json`));
    Object.assign(obj.sys.solver, patch);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
}
for (const id of [0, 1, 2]) {
    const { sys } = JSON.parse(await read(`archive-settings-${id}.json`));
    const text = JSON.stringify({ sys });
    await loadSystemSettingsArchive(source, text);
    await assert.rejects(loadSystemArchive(source, text));
}
