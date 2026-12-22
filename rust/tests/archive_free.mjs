// Replay gravity, a moving point force, spring-only coupling and floating joints.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");

const dt = 1 / 128;

function advance(sim, id, resume, step, rows, moving) {
    const expected = rows[24 * id + (resume ? step + 7 : step - 1)];
    const { time, bodies, torques } = sim.step(dt);
    assert.deepEqual(torques, []);
    const actual = [id, +resume, step, time];
    const momentum = [0, 0, 0];
    let mass = 0;
    for (const [i, body] of bodies.entries()) {
        actual.push(...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity);
        mass += i + 2;
        const stretch = id === 1 ? .125 * i : 0;
        // v_i = v_0 + omega x (i,0,i/4), plus stretch in the spring-only case.
        const initial = moving ? [.5 + stretch - .3125 * i, .25 + .3125 * i, -.125 + 1.25 * i] : [0,0,0];
        body.velocity.forEach((v, j) => momentum[j] += (i + 2) * (v - initial[j]));
    }
    const impulse = 12 * time * (1 - 2 * (time - dt));
    [0.25, -0.5, -2].forEach((g, i) =>
        assert.ok(Math.abs(momentum[i] - g * mass * time - (i === 1 ? impulse : 0)) < 1e-12));
    const load = sim.appliedLoad(bodies.length - 1);
    actual.push(...load.force, ...load.torque);
    if (id > 0) {
        const s = sim.linearSpringState(0);
        actual.push(s.length, s.speed, s.force);
    }
    for (let i = 0; i < id - 1; ++i) {
        const r = sim.sphericalReaction(i);
        actual.push(...r.force, ...r.torque);
    }
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-10,
        `case ${id}, resume ${resume}, step ${step}, field ${i}: ${v} vs ${expected[i]}`));
}

for (const [mode, file] of [["free", "archive-free.csv"], ["moving", "archive-moving.csv"]]) {
    const rows = (await read(file)).trim().split("\n").map(r => r.split(",").map(Number));
    assert.equal(rows.length, 96);
    const moving = mode === "moving";
    for (let id = 0; id < 4; ++id) {
        const live = await loadSystemArchive(source, await read(`archive-${mode}-${id}.json`));
        assert.equal(live.bodyIds.length, [1, 2, 2, 3][id]);
        assert.equal(live.sphericalJoints.length, Math.max(0, id - 1));
        assert.equal(live.linearSprings.length, Number(id > 0));
        assert.deepEqual(live.motors, []);
        for (let step = 1; step <= 16; ++step) {
            advance(live, id, false, step, rows, moving);
            if (step !== 8) continue;
            const file = `archive-${mode}-resume-${id}.json`;
            const saved = live.checkpointJson();
            if (process.argv[3]) await writeFile(join(process.argv[3], file), saved);
            for (const checkpoint of [await read(file), saved]) {
                await assert.rejects(loadSystemArchive(source, checkpoint));
                const restored = await loadSystemCheckpoint(source, checkpoint);
                assert.deepEqual(restored.bodyIds, live.bodyIds);
                assert.deepEqual(restored.sphericalJoints, live.sphericalJoints);
                for (let k = 9; k <= 16; ++k) advance(restored, id, true, k, rows, moving);
                assert.doesNotThrow(() => restored.checkpointJson());
            }
            assert.throws(() => live.step(0));
            assert.equal(live.checkpointJson(), saved);
        }
        live.reset();
        advance(live, id, false, 1, rows, moving);
    }
}
for (const edit of [
    a => { a.bodies[0].variables.offset = 6; },
    a => { a.bodies[0].gyro.x += 1; },
    a => { a.bodies[0].disable_gyrotorque = true; },
    a => { delete a.links; },
]) {
    const doc = JSON.parse(await read("archive-free-resume-0.json"));
    edit(doc.sys.assembly);
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)));
}

for (const edit of [
    b => { b.m_csys_dt.rot.e0 += 1; },
    b => { b.m_csys_dtdt.pos.x = 1; },
    b => { b.gyro.x += 1; },
]) {
    const doc = JSON.parse(await read("archive-moving-0.json"));
    edit(doc.sys.assembly.bodies[0]);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}
