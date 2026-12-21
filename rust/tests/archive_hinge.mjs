import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { loadSystemArchive, loadSystemCheckpoint } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(file, import.meta.url), "utf8");
const dt = 1 / 128;
const zero = { force: [0, 0, 0], torque: [0, 0, 0] };
function advance(live, id, restart, step, rows, name) {
    const row = rows[12 * id + (restart ? step + 3 : step - 1)];
    const { time, bodies, torques } = live.step(dt);
    const { force, torque } = live.hingeReaction(0);
    assert.equal(torques.length, id ? 1 : 0);
    const actual = [id, restart, step, time];
    for (const b of bodies.slice(-2)) actual.push(...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity);
    actual.push(torques[0] ?? 0, ...force, ...torque);
    if (name !== "hinge") {
        // Compare the actual serialized body-axis gyro against C++ omega × I omega.
        const saved = JSON.parse(live.checkpointJson()).sys.assembly.bodies;
        for (const { gyro } of saved.slice(-2)) actual.push(gyro.x, gyro.y, gyro.z);
    }
    assert.deepEqual(live.appliedLoad(0), zero);
    assert.throws(() => live.appliedLoad(bodies.length));
    if (name === "loads" || name === "spring") {
        const applied = live.appliedLoad(bodies.length - 1);
        actual.push(...applied.force, ...applied.torque);
    }
    if (name === "spring") {
        const { angle, deformation, speed, torque } = live.springState(0);
        actual.push(angle, deformation, speed, torque);
    }
    assert.equal(row.length, {hinge: 37, tilted: 43, loads: 49, spring: 53}[name]);
    assert.equal(actual.length, row.length);
    actual.forEach((x, i) => assert.ok(Math.abs(x - row[i]) < 1e-10,
        `case ${id}, restart ${restart}, step ${step}, field ${i}: ${x} vs ${row[i]}`));
}
for (const [name, file] of [["hinge", "archive-hinge.csv"], ["tilted", "archive-tilted.csv"], ["loads", "archive-loads.csv"], ["spring", "archive-spring.csv"]]) {
    const rows = (await read(file)).trim().split("\n").map(row => row.split(",").map(Number));
    assert.equal(rows.length, 36);
    for (let id = 0; id < 3; ++id) {
        const text = await read(`archive-${name}-${id}.json`);
        const file = `archive-${name}-resume-${id}.json`;
        const raw = JSON.parse(text).sys.assembly.links;
        const mate = raw.find(link => link._type === "ChLinkMateGeneric");
        const live = await loadSystemArchive(source, text);
        assert.deepEqual(live.hinges, [{
            id: mate._object_ID, first: mate.m_body1._reference_ID, second: mate.m_body2._reference_ID,
        }]);
        const springs = raw.filter(link => link._type === "ChLinkRSDA");
        assert.deepEqual(live.springs, springs.map(s => ({
            id: s._object_ID, first: s.m_body1._reference_ID, second: s.m_body2._reference_ID,
        })));
        assert.throws(() => live.springState(-1));
        assert.throws(() => live.springState(springs.length));
        if (name === "spring" && id === 2) {
            assert.ok(Math.abs(live.springState(0).angle + 2 * Math.PI) < 1e-13);
        }
        assert.equal(live.motors.length, id ? 1 : 0);
        if (id) {
            assert.equal(live.motorKind(0), "speed");
            assert.equal(live.motors[0].id, raw.find(link => link.m_func)._object_ID);
        }
        assert.throws(() => live.hingeReaction(-1));
        assert.throws(() => live.hingeReaction(1));
        assert.deepEqual(live.hingeReaction(0), zero);
        for (let step = 1; step <= 8; ++step) {
            advance(live, id, 0, step, rows, name);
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
                assert.deepEqual(restored.springs, live.springs);
                assert.deepEqual(restored.hingeReaction(0), zero);
                for (let k = 5; k <= 8; ++k) advance(restored, id, 1, k, rows, name);
                restored.reset();
                assert.deepEqual(restored.hingeReaction(0), zero);
                advance(restored, id, 1, 5, rows, name);
            }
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

// A stale body-space gyro must not be applied as a user torque.
{
    const doc = JSON.parse(await read("archive-tilted-resume-2.json"));
    doc.sys.assembly.bodies[1].gyro.x = 0;
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(doc)));
}

// Reject a carrier joining nonparallel axes, even when each individual
// hinge starts with coincident markers.
{
    const doc = JSON.parse(await read("archive-chain-0.json"));
    const second = doc.sys.assembly.links[1];
    const tilted = { e0: Math.cos(0.2), e1: Math.sin(0.2), e2: 0, e3: 0 };
    for (const frame of [second.m_frame1, second.m_frame2]) frame.m_csys.rot = tilted;
    await assert.rejects(loadSystemArchive(source, JSON.stringify(doc)));
}

// A centered speed motor sees projected inertia. At constant speed the
// gyroscopic moment remains transverse to the marker axis.
{
    const doc = JSON.parse(await read("core-archive-0.json"));
    const { bodies, links } = doc.sys.assembly;
    for (const frame of [links[0].m_frame1, links[0].m_frame2]) {
        frame.m_csys.rot = { e0: 0.8, e1: 0.6, e2: 0, e3: 0 };
    }
    bodies[1].variables.inertia.data = [1, 0, 0, 0, 1.25, 0, 0, 0, 0.875];
    const live = await loadSystemArchive(source, JSON.stringify(doc));
    const inertia = 1.25 * 0.96 ** 2 + 0.875 * 0.28 ** 2;
    assert.ok(Math.abs(live.step(dt).torques[0] - Math.PI * inertia / dt) < 1e-10);
    const snapshot = live.checkpointJson();
    const { gyro } = JSON.parse(snapshot).sys.assembly.bodies[1];
    assert.ok(Math.abs(gyro.x - 0.375 * 0.96 * 0.28 * Math.PI ** 2) < 1e-12);
    const resumed = await loadSystemCheckpoint(source, snapshot);
    assert.ok(Math.abs(resumed.step(dt).torques[0]) < 1e-10);
}

for (const edit of [
    b => b.Xforce.x += 0.1,
    b => b.Xtorque.y += 0.1,
    b => b.forces[0].app_point_abs.z += 0.1,
    b => b.forces[0].vreldir.x += 0.1,
    b => b.forces[0].alignment_frame_type = "LOCAL",
    b => b.forces[0].force_type = "UNKNOWN",
    b => b.forces[0].ChTime = 0,
    b => b.forces[1].vdir.y += 0.1,
]) {
    const obj = JSON.parse(await read("archive-loads-resume-1.json"));
    edit(obj.sys.assembly.bodies.at(-1));
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(obj)));
}
{
    const obj = JSON.parse(await read("archive-loads-0.json"));
    obj.sys.assembly.bodies[1].forces[0].f_time.m_ang_coeff = 1e308;
    const sim = await loadSystemArchive(source, JSON.stringify(obj));
    const before = sim.appliedLoad(1);
    assert.throws(() => sim.step(0.25));
    assert.deepEqual(sim.appliedLoad(1), before);
    assert.deepEqual(sim.hingeReaction(0), zero);
    assert.throws(() => sim.checkpointJson());
}

// A shared ChFunctionRamp is defined earlier in the C++ body traversal.
// JSON serialization can sort f_z before move_y without changing this relation.
{
    const obj = JSON.parse(await read("archive-loads-1.json"));
    const force = obj.sys.assembly.bodies.at(-1).forces[0];
    force.f_z = { _type: "ChFunctionRamp", _reference_ID: force.move_y._object_ID };
    const sim = await loadSystemArchive(source, JSON.stringify(obj));
    assert.deepEqual(sim.appliedLoad(2).force, [0, 12, 0]);
    sim.step(dt);
    assert.deepEqual(sim.appliedLoad(2).force, [0, 9.75, 0.75 * dt]);
    const restored = await loadSystemCheckpoint(source, sim.checkpointJson());
    assert.deepEqual(restored.appliedLoad(2).force, sim.appliedLoad(2).force);
}

for (const change of [
    r => r.m_stiff = true,
    r => r.m_k = -1,
    r => r.m_csys1.rot = {e0: 1, e1: 0, e2: 0, e3: 0},
    r => r.m_body2 = r.m_body1,
    r => r.m_angle_dt += 0.125,
    r => r.m_last_angle += 0.125,
    r => r.m_turns = 0.5,
]) {
    const obj = JSON.parse(await read("archive-spring-resume-1.json"));
    change(obj.sys.assembly.links.find(link => link._type === "ChLinkRSDA"));
    await assert.rejects(loadSystemCheckpoint(source, JSON.stringify(obj)));
}
