import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const rows = (await read("archive-multi.csv")).trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 52);
const dt = 1 / 128;
function compare(state, id, restart, step, referenceRows = rows) {
    const row = referenceRows[8 * id + 4 * Math.min(id, 3) + (restart ? 8 + step - 5 : step - 1)];
    assert.equal(row.length, 32);
    assert.deepEqual(row.slice(0, 4), [id, restart, step, state.time]);
    for (const i of [0, 1]) {
        const b = state.bodies[1 + i];
        const data = [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity, state.torques[i]];
        assert.equal(data.length, 14);
        data.forEach((x, k) => {
            const reference = row[4 + 14 * i + k];
            assert.ok(Math.abs(x - reference) < 1e-10,
                `case ${id} restart ${restart} step ${step} rotor ${i} field ${k}: ${x} vs ${reference}`);
        });
    }
}
const chain = (await read("archive-chain.csv")).trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(chain.length, 48);
const psor = (await read("archive-psor.csv")).trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(psor.length, 52);
for (const [name, data, count, converged] of [["multi", rows, 5, 3], ["chain", chain, 4, 4], ["psor", psor, 5, 3]]) {
    for (let id = 0; id < count; id++) {
        const text = await read(`archive-${name}-${id}.json`);
        const original = JSON.parse(text).sys.solver;
        const file = `archive-${name}-resume-${id}.json`;
        const cpp = await read(file);
        const live = await loadSystemArchive(source, text);
        assert.deepEqual(JSON.parse(live.toJson()).sys.solver, original);
        for (let step = 1; step <= 8; ++step) {
            compare(live.step(dt), id, 0, step, data);
            if (step !== 4) continue;
            if (id >= converged) {
                // Short BB, APGD and PSOR solves leave excessive velocity and spin errors.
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
                assert.deepEqual(restored.state().torques, [0, 0]);
                assert.throws(() => restored.checkpointJson());
                for (let k = 5; k <= 8; ++k) compare(restored.step(dt), id, 1, k, data);
                assert.deepEqual(JSON.parse(restored.checkpointJson()).sys.solver, original);
                restored.reset();
                compare(restored.step(dt), id, 1, 5, data);
            }
        }
        live.reset();
        compare(live.step(dt), id, 0, 1, data);
    }
}
for (const id of [0, 2]) {
    const obj = JSON.parse(await read(`archive-multi-${id}.json`));
    obj.sys.solver.m_max_iterations = 5001;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
}

// References identify rotors independently of the assembly variable order.
{
    const obj = JSON.parse(await read("archive-multi-0.json"));
    const bodies = obj.sys.assembly.bodies;
    [bodies[1], bodies[2]] = [bodies[2], bodies[1]];
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    for (let step = 1; step <= 8; step++) {
        const state = live.step(dt);
        const [support, second, first] = state.bodies;
        compare({ ...state, bodies: [support, first, second] }, 0, 0, step);
    }
}

// A failure in the second motor cannot advance the first one.
{
    const obj = JSON.parse(await read("archive-multi-0.json"));
    obj.sys.assembly.links[1].m_func.m_ang_coeff = Number.MAX_VALUE;
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    live.step(2);
    const before = live.state();
    assert.throws(() => live.step(2));
    assert.deepEqual(live.state(), before);
}

// Connecting both links between the two moving bodies leaves no path to ground.
for (const [file, load] of [["archive-chain-0.json", loadSystemArchive],
                            ["archive-chain-resume-0.json", loadSystemCheckpoint]]) {
    const obj = JSON.parse(await read(file));
    const { links, bodies } = obj.sys.assembly;
    links[0].m_body2._reference_ID = bodies[2]._object_ID;
    // Initial documents may still be inspected. Instantiating their
    // dynamics and loading a live checkpoint both require a valid tree.
    if (load === loadSystemCheckpoint) await assert.rejects(load(source, JSON.stringify(obj)));
    else {
        const archive = await load(source, JSON.stringify(obj));
        assert.throws(() => archive.step(dt));
    }
}

// Two coaxial rotors can move together when their carrier is offset.
{
    const obj = JSON.parse(await read("archive-chain-1.json"));
    const { links, bodies } = obj.sys.assembly;
    bodies[2].m_csys.pos.x = bodies[1].m_csys.pos.x;
    links[1].m_frame1.m_csys.pos.x = 0;
    links[1].m_frame2.m_csys.pos.x = 0;
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    const [, a, b] = live.step(dt).bodies;
    assert.ok(Math.abs(a.velocity[1]) > 0.1);
    assert.ok(Math.abs(a.velocity[1] - b.velocity[1]) < 1e-12);
    const saved = live.checkpointJson();
    const restored = await loadSystemCheckpoint(source, saved);
    restored.step(dt);
    const stale = JSON.parse(saved);
    stale.sys.assembly.bodies[2].m_csys_dt.pos.y = 0;
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(stale)));
}

for (const invalid of [
    { m_max_iterations: 50001 }, { m_shlambda: 1.25 }, { m_omega: 2 }, { verbose: true },
]) {
    const doc = JSON.parse(await read("archive-psor-0.json"));
    Object.assign(doc.sys.solver, invalid);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}
