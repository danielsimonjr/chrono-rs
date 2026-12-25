import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRoboSimianUrdf } from "../web/chrono.mjs";

// Replays robot-robosimian-urdf.csv through Wasm with the bounds of robot_robosimian_urdf.rs: the model of RoboSimianURDF, its
// motor functions, the start pose with its checkpoint, the steps after loadCheckpoint on a floor and the wheel motors.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = (await readFile(new URL("robot-robosimian-urdf.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = kind => data.filter(r => r[0] === kind);
const file = name => readFile(new URL(`../../data/robot/robosimian/${name}`, import.meta.url));
const text = async name => (await file(name)).toString("utf8");
const [start, cycle, stop] = await Promise.all(["start", "cycle", "stop"].map(t => text(`actuation/driving_${t}.txt`)));
const files = { urdf: await text("rs.urdf"), sled: new Uint8Array(await file("stl/robosim_sled_coll.stl")),
    motorNames: await text("actuation/motor_names.txt"), start, cycle, stop };
const options = { position: [1, 2, 3], poseDuration: 0.2, holdDuration: 0.05, compiledQuirks: true };
const create = (o = {}) => createRoboSimianUrdf(module, files, { ...options, ...o });
const STEP = 1e-3;
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
const near = (name, row, reference, bound, worst, group) => {
    assert.equal(row.length, reference.length, name);
    row.forEach((a, i) => {
        const e = Math.abs(a - reference[i]);
        assert.ok(e <= bound, `${name} value ${i}: ${a} vs ${reference[i]}`);
        worst[group] = Math.max(worst[group], e);
    });
};

{
    const robot = await create(), worst = [0], parts = robot.parts(), links = robot.links(), g = robot.geometry();
    assert.deepEqual([rows(0).length, parts.length, rows(1).length, links.length], [43, 43, 42, 42]);
    rows(0).forEach((v, i) => {
        const p = parts[i];
        near("body", [p.mass, ...p.com, ...p.position, ...sign(p.rotation, v.slice(11, 15)), ...p.inertia], v.slice(4), 1e-12, worst, 0);
        assert.deepEqual([p.fixed, p.collides].map(Number), v.slice(2, 4));
    });
    const kinds = { lock: 0, speedMotor: 2, angleMotor: 3 };
    rows(1).forEach((v, i) => {
        const l = links[i];
        assert.deepEqual([kinds[l.kind], l.first, l.second], v.slice(2, 5));
        near("link", [...l.position, ...sign(l.rotation, v.slice(8, 12))], v.slice(5), 1e-12, worst, 0);
    });
    const v = rows(2)[0], extreme = f => [0, 1, 2].map(k => f(...g.sled.map(p => p[k]))), [w] = g.wheel;
    assert.equal(w.kind, "cylinder");
    near("geometry", [g.wheelRadius, ...extreme(Math.min), ...extreme(Math.max), g.sled.length, w.radius, w.height, ...w.position,
        ...w.rotation], [v[1], ...v.slice(9)], 1e-15, worst, 0);
    console.log(`robot-robosimian-urdf model: 86 samples, largest error ${worst}`);
}

{
    const robot = await create(), worst = [0];
    let phase;
    for (const v of rows(3)) {
        if (v[1] === 9) robot.setLocomotionPhase("stop");
        ({ phase } = robot.updateActuation(v[1]));
        near("function", robot.motors().map(m => m[0]), v.slice(2), 1e-14, worst, 0);
    }
    assert.equal(rows(3).length, 10);
    assert.equal(phase, "stop");
    console.log(`robot-robosimian-urdf actuation: 10 samples, largest error ${worst}`);
}

const head = rows(5)[0];
const compiled = `SYSTEM\n${head[1]}\n${head[2]} ${head[3]}\n${rows(6).map(v => v[3]).join("\n")}\n`;
{
    const robot = await create(), end = robot.simulateToStartPose(STEP), worst = [0, 0], { time, bodies } = robot.state();
    assert.equal(time, head[1]);
    rows(4).forEach((v, i) => {
        const b = bodies[i];
        near("pose", [...b.com, ...sign(b.rotation, v.slice(5, 9))], v.slice(2, 9), 1e-13, worst, 0);
        near("rate", [...b.velocity, ...b.angularVelocity], v.slice(9), 1e-11, worst, 1);
    });
    const lines = end.checkpoint.trimEnd().split("\n"), states = lines.slice(3).map(Number), expected = rows(6);
    assert.deepEqual([lines[0], Number(lines[1]), lines[2], states.length], ["SYSTEM", head[1], "298 256", 554]);
    // The reference holds the lowest wheel, wheelBottom the first one; they differ by 4e-6 m.
    const { wheelRadius } = robot.geometry(), bottoms = robot.wheels().map(w => w.position[2] - wheelRadius);
    assert.equal(end.wheelBottom, bottoms[0]);
    assert.ok(Math.abs(Math.min(...bottoms) - head[4]) < 1e-12);
    expected.forEach((v, i) => {
        const at = i - i % 7 + 3;
        const same = i >= 294 || i % 7 < 3 || [0, 1, 2, 3].reduce((d, k) => d + states[at + k] * expected[at + k][3], 0) >= 0;
        near("state", [same ? states[i] : -states[i]], [v[3]], [1e-13, 1e-11][v[1]], worst, v[1]);
    });
    assert.equal(expected.length, 554);
    console.log(`robot-robosimian-urdf start pose and checkpoint: 597 samples, largest errors ${worst}`);
    const again = await create();
    again.loadCheckpoint(end.checkpoint);
    assert.equal(again.checkpoint().split("\n").length, end.checkpoint.split("\n").length);
    near("restored", again.state().bodies.flatMap(b => b.com), bodies.flatMap(b => b.com), 1e-15, [0], 0);
}

{
    const robot = await create(), worst = [0, 0, 0], late = [0, 0, 0];
    robot.loadCheckpoint(compiled);
    robot.fixTorso(false);
    robot.addFloor({ height: head[4] + 1e-4 });
    for (const v of rows(7)) {
        robot.updateActuation(robot.state().time);
        robot.step(STEP);
        const torso = robot.state().bodies[1], wheels = robot.wheels(), at = i => v.slice(15 + 6 * i, 18 + 6 * i);
        const early = v[1] < 18, [out, bounds] = early ? [worst, [1e-8, 1e-6]] : [late, [1e-4, 1e-2]];
        near("pose", [...torso.com, ...sign(torso.rotation, v.slice(5, 9)), ...wheels.flatMap(w => w.position)],
            [...v.slice(2, 9), ...[0, 1, 2, 3].flatMap(at)], bounds[0], out, 0);
        near("rate", [...torso.velocity, ...torso.angularVelocity], v.slice(9, 15), bounds[1], out, 1);
        // Later a wheel takes one more contact point in another step, see the Rust test.
        wheels.forEach((w, i) => {
            near("force", w.contactForce, v.slice(18 + 6 * i, 21 + 6 * i), early ? 0.01 : 100, out, 2);
        });
    }
    assert.equal(rows(7).length, 30);
    console.log(`robot-robosimian-urdf floor: 18 samples, largest errors ${worst}, 12 late samples ${late}`);
}

{
    const robot = await create(), worst = [0], v = rows(8)[0];
    robot.activate("FR", 7, 0, -2);
    robot.activate("RL", 7, 0, 1);
    for (let i = 0; i < 10; i++) robot.step(STEP);
    near("angle", robot.motorAngles().angles.filter((_, i) => i % 8 === 7), v.slice(1, 5), 1e-12, worst, 0);
    near("state", robot.checkpoint().trimEnd().split("\n").slice(-4).map(Number), v.slice(5), 1e-12, worst, 0);
    console.log(`robot-robosimian-urdf wheels: 1 sample, largest error ${worst}`);
}

// The default takes the pose and holds the loaded one: no jump at 1.17 m/s.
{
    const at = (await create({ compiledQuirks: false })).parts()[0].position;
    assert.deepEqual(at, [1, 2, 3]);
    assert.deepEqual((await create()).parts()[0].position, [0, 0, 1.5]);
    const speed = async compiledQuirks => {
        const robot = await create({ compiledQuirks });
        robot.loadCheckpoint(compiled);
        robot.fixTorso(false);
        robot.updateActuation(robot.state().time);
        robot.step(STEP);
        return robot.state().bodies[1].velocity;
    };
    assert.ok(Math.hypot(...await speed(false)) < 7 * 7.5e-3 + 9.81e-3);
    assert.ok((await speed(true))[2] < -1.1);
}

// The link names of the URDF file and the checkpoint file of RoboSimianURDF.cpp:147 and 183.
{
    const robot = await create({ locomotionMode: "Scull", outputDirectory: "out" }), names = robot.parts().map(p => p.name);
    assert.ok(names.every(n => files.urdf.includes(`<link name="${n}"`)) && new Set(names).size === 43);
    assert.deepEqual([names[1], names[42]], ["torso", "sled"]);
    assert.equal(robot.checkpointPath(), "out/checkpoint.Scull.txt");
    assert.equal((await create()).checkpointPath(), "./checkpoint.Drive.txt");
}

// A verbose robot gives the line that the driver prints for a change of the phase.
{
    const robot = await create();
    let lines = 0;
    for (const on of [false, true]) {
        robot.setVerbose(on);
        for (let i = 0; i < 40; i++) {
            const { change } = robot.updateActuation(0.05 * i + 1e-3), line = robot.message();
            assert.equal(line !== null, on && change !== null);
            if (line) lines++;
        }
        robot.setLocomotionPhase("pose");
    }
    assert.ok(lines > 1);
    assert.throws(() => robot.setVerbose(1), RangeError);
}

// Rejections leave the robot unchanged.
{
    const robot = await create();
    robot.updateActuation(0.01);
    const before = JSON.stringify([robot.state(), robot.motors()]);
    for (const f of [
        () => robot.updateActuation(NaN), () => robot.step(0), () => robot.step(NaN), () => robot.simulateToStartPose(0),
        () => robot.simulateToStartPose(3e-6), () => robot.setLocomotionPhase("run"), () => robot.activate("XX", 0, 0, 0),
        () => robot.activate("FR", 8, 0, 0), () => robot.fixTorso(1), () => robot.addFloor({ height: NaN }),
        () => robot.addFloor({ height: 0, friction: -1 }), () => robot.loadCheckpoint(""), () => robot.loadCheckpoint("SYSTEM\n0\n"),
        () => robot.loadCheckpoint(compiled.replace("298 256", "298 255")), () => robot.loadCheckpoint(compiled + " ".repeat(1 << 20)),
    ]) assert.throws(f);
    assert.equal(JSON.stringify([robot.state(), robot.motors()]), before);
    for (const [f, o] of [[{ urdf: "" }, {}], [{ urdf: "<robot name='r'><link name='a'/></robot>" }, {}], [{ sled: files.urdf }, {}],
        [{ sled: files.sled.slice(0, 84) }, {}], [{ sled: new Uint8Array((1 << 20) + 1) }, {}], [{ motorNames: "limb1_joint1" }, {}],
        [{ cycle: "1 2 3" }, {}], [{ extra: 1 }, {}], [{}, { position: [0, 0] }], [{}, { position: [0, NaN, 0] }],
        [{}, { rotation: [0, 0, 0, 0] }], [{}, { poseDuration: -1 }], [{}, { compiledQuirks: 1 }], [{}, { other: 1 }],
        [{}, { locomotionMode: "Run" }], [{}, { outputDirectory: "" }], [{}, { outputDirectory: "x".repeat(4097) }]]) {
        await assert.rejects(createRoboSimianUrdf(module, { ...files, ...f }, { ...options, ...o }));
    }
}

// The largest tables: 65536 lines take less than 96 MiB over the constructor, an update, a step and the start pose; one more line fails.
{
    const instance = await WebAssembly.instantiate(module, {});
    const line = (t, tail) => `${t} ${Array(32).fill("0").join(" ")}${tail}`;
    const table = lines => {
        const width = Math.floor((1 << 24) / (lines + 1)) - 90;
        return Array.from({ length: lines }, (_, i) => line(i, " ".repeat(Math.max(0, width - 5)))).join("\n");
    };
    const wasm = instance.exports ?? instance, encode = t => new TextEncoder().encode(t);
    const init = lines => {
        const parts = [encode(files.urdf), files.sled, encode(files.motorNames), encode(`\0${table(lines)}\n\0`)];
        const size = parts.reduce((n, b) => n + b.length, 0), at = wasm.input_buffer(size) >>> 0;
        parts.reduce((p, b) => (new Uint8Array(wasm.memory.buffer, p, b.length).set(b), p + b.length), at);
        return wasm.robosimian_urdf_init(...parts.slice(0, 3).map(b => b.length), 0, 0, 1.5, 1, 0, 0, 0, 0);
    };
    assert.ok(init(1 << 16));
    assert.ok(wasm.robosimian_urdf_durations(0.002, 0));
    assert.ok(wasm.robosimian_urdf_update(0) > 0 && wasm.robosimian_urdf_step(1e-3));
    assert.ok(wasm.robosimian_urdf_start_pose(1e-3) > 0);
    const size = wasm.memory.buffer.byteLength;
    assert.ok(size < 96 * 2 ** 20, `${size} bytes`);
    assert.ok(!init((1 << 16) + 1));
    console.log(`robot-robosimian-urdf memory: ${(size / 2 ** 20).toFixed(1)} MiB`);
}
