import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const rows = (await read("archive-hinge.csv")).trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 36);
const dt = 1 / 128;
const zero = { force: [0, 0, 0], torque: [0, 0, 0] };
function advance(live, id, restart, step) {
    const row = rows[12 * id + (restart ? step + 3 : step - 1)];
    const { time, bodies, torques } = live.step(dt);
    const { force, torque } = live.hingeReaction(0);
    assert.equal(torques.length, id ? 1 : 0);
    const actual = [id, restart, step, time];
    for (const b of bodies.slice(-2)) actual.push(...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity);
    actual.push(torques[0] ?? 0, ...force, ...torque);
    assert.equal(row.length, 37);
    assert.equal(actual.length, row.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - row[i]) < 1e-10,
        `case ${id}, restart ${restart}, step ${step}, field ${i}: ${x} vs ${row[i]}`));
}
for (let id = 0; id < 3; ++id) {
    const text = await read(`archive-hinge-${id}.json`);
    const file = `archive-hinge-resume-${id}.json`;
    const raw = JSON.parse(text).sys.assembly.links;
    const mate = raw[id === 1 ? 1 : 0];
    const live = await loadSystemArchive(source, text);
    assert.deepEqual(live.hinges, [{
        id: mate._object_ID, first: mate.m_body1._reference_ID, second: mate.m_body2._reference_ID,
    }]);
    assert.equal(live.motors.length, id ? 1 : 0);
    if (id) {
        assert.equal(live.motorKind(0), "speed");
        assert.equal(live.motors[0].id, raw[id === 1 ? 0 : 1]._object_ID);
    }
    assert.throws(() => live.hingeReaction(-1));
    assert.throws(() => live.hingeReaction(1));
    assert.deepEqual(live.hingeReaction(0), zero);
    for (let step = 1; step <= 8; ++step) {
        advance(live, id, 0, step);
        if (step !== 4) continue;
        const saved = live.checkpointJson();
        if (process.argv[3]) await writeFile(join(process.argv[3], file), saved);
        const expected = live.hingeReaction(0);
        assert.throws(() => live.step(-dt));
        assert.deepEqual(live.hingeReaction(0), expected);
        assert.equal(live.checkpointJson(), saved);
        for (const checkpoint of [await read(file), saved]) {
            await assert.rejects(loadSystemArchive(source, checkpoint));
            const restored = await loadSystemCheckpoint(source, checkpoint);
            assert.deepEqual(restored.hinges, live.hinges);
            assert.deepEqual(restored.hingeReaction(0), zero);
            for (let k = 5; k <= 8; ++k) advance(restored, id, 1, k);
            restored.reset();
            assert.deepEqual(restored.hingeReaction(0), zero);
            advance(restored, id, 1, 5);
        }
    }
}
for (const patch of [{ c_x: false }, { c_rx: false }, { c_rz: true }, { rot_offset: 0 }, { mrot: 0 }]) {
    const obj = JSON.parse(await read("archive-hinge-2.json"));
    Object.assign(obj.sys.assembly.links[0], patch);
    await assert.rejects(loadSystemArchive(source, JSON.stringify(obj)));
}

// A passive record can precede the only editable motor.
{
    const obj = JSON.parse(await read("archive-hinge-2.json"));
    const fn = obj.sys.assembly.links[1].m_func;
    delete fn._version_ChFunctionRamp;
    delete fn.m_y0;
    delete fn.m_ang_coeff;
    Object.assign(fn, { _type: "ChFunctionConst", _version_ChFunctionConst: 0, m_constant: 0.5 });
    const live = await loadSystemArchive(source, JSON.stringify(obj));
    live.step(dt);
    live.setConstant(fn._object_ID, -0.75);
    assert.deepEqual(live.hingeReaction(0), zero);
    assert.ok(Math.abs(live.step(dt).bodies[1].angularVelocity[2] + 0.75) < 1e-10);
}
