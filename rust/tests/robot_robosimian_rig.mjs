import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRoboSimian, ROBOSIMIAN_COLLISION } from "../web/chrono.mjs";

// Replays robot-robosimian-rig.csv through Wasm with the bounds of robot_robosimian_rig.rs: motor torques and wheel motion in
// flight, contacts of every part, steps on a floor, wheel angles over several turns, the direct-drive wheel and the output lines.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = (await readFile(new URL("robot-robosimian-rig.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(","));
const rows = kind => text.filter(r => r[0] === String(kind)).map(r => r.map(Number));
const data = name => readFile(new URL(`../../data/robot/robosimian/${name}`, import.meta.url), "utf8");
const sled = await data("obj/robosim_sled_coll.obj");
const turn = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
const mul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
const X = [1, 0, 0], Y = [0, 1, 0], Z = [0, 0, 1], over = turn(X, Math.PI), tilt = mul(turn(X, 0.02), turn(Y, 0.01));
const near = (name, row, reference, bound, worst, group) => {
    assert.equal(row.length, reference.length);
    row.forEach((a, i) => {
        const e = Math.abs(a - reference[i]);
        worst[group] = Math.max(worst[group], e);
        assert.ok(e <= bound, `${name} value ${i}: ${a} vs ${reference[i]}`);
    });
};
const flying = async wheelMode => {
    const robot = await createRoboSimian(module, { position: [0.5, -0.25, 1.5], rotation: mul(turn(Z, 0.5), turn(Y, 0.1)), wheelMode });
    robot.enableCollision(ROBOSIMIAN_COLLISION.none);
    return robot;
};

{
    const robot = await flying("speed");
    const modes = robot.locomotionModes();
    assert.deepEqual(modes.map(m => m.name), ["Walk", "Scull", "Inchworm", "Drive"]);
    assert.deepEqual(modes[0], { name: "Walk", start: null, cycle: "walking_cycle.txt", stop: null });
    const { start, cycle, stop } = modes[3];
    const [a, b, c] = await Promise.all([start, cycle, stop].map(f => data(`actuation/${f}`)));
    await robot.setDriver({ start: a, cycle: b, stop: c, pose: 0.25, hold: 0.05 });
    robot.setOutputDirectory("out", "flight");
    assert.equal(robot.outputPaths()[3], "out/flight_limb3.dat");
    const worst = [0, 0, 0], lines = text.filter(r => r[0] === "5");
    let compared = 0;
    for (const v of rows(0)) {
        robot.step(1e-3);
        const limbs = robot.limbs();
        // The last 32 values are the torque of the joint drift, which the drives do not have.
        near("torque", limbs.flatMap(l => l.motorTorques).map((t, i) => t - v[58 + i]), v.slice(2, 34), 1e-7, worst, 0);
        near("wheel position", limbs.flatMap(l => l.wheelPosition), v.slice(34, 46), 1e-11, worst, 1);
        near("wheel speed", limbs.flatMap(l => l.wheelAngularVelocity), v.slice(46, 58), 1e-9, worst, 2);
        const output = robot.output();
        for (const line of lines.filter(l => Number(l[1]) === v[1])) {
            const words = output[line[2]].trimEnd().split("  ");
            assert.equal(words.length, 41);
            assert.deepEqual([words[0], ...words.slice(25)], [line[3], ...line.slice(28)]);
            compared++;
        }
    }
    assert.equal(compared, 8);
    assert.deepEqual(robot.limbs().map(l => [l.name, l.firstBody, l.wheelBody]),
        [["FR", 2, 11], ["RR", 12, 21], ["RL", 22, 31], ["FL", 32, 41]]);
    console.log(`robot-robosimian-rig flight: 60 samples, largest errors ${worst}`);

    // RS_DriverCallback over the start of the cycle phase.
    assert.deepEqual(robot.progress().change, null);
    let progress;
    for (let i = 0; i < 330 && progress?.change?.to !== "cycle"; i++) {
        robot.step(5e-3);
        progress = robot.progress();
    }
    assert.equal(progress.change.to, "cycle");
    assert.ok(progress.startTime > 0.3 && Math.abs(progress.duration - 5e-3) < 1e-12);
    assert.ok(Math.abs(progress.averageSpeed * progress.duration - progress.distance) < 1e-12);

    assert.deepEqual([0, 1, 2].map(i => robot.partName(i)), ["chassis", "sled", "limb1_link1"]);
    robot.setPartName(2, "first");
    assert.equal(robot.partName(2), "first");
    const state = JSON.stringify([robot.state(), robot.motors()]);
    robot.activateLimb("RL", 9, [1, 2, 3, 4, 5, 6, 7, 8]);
    assert.deepEqual(robot.motors().slice(16, 24).map(m => m[0]), [-1, -2, -3, -4, -5, -6, -7, -8]);
    const motors = JSON.stringify(robot.motors());
    for (const refused of [() => robot.activateLimb("RL", 9, [1]), () => robot.activateLimb("XX", 9, [1, 2, 3, 4, 5, 6, 7, 8]),
        () => robot.setPartName(42, "x"), () => robot.setPartName(2, "x".repeat(4097)), () => robot.setSledMesh("v 0 0 0"),
        () => robot.addFloor({ height: NaN }), () => robot.addFloor({ height: 0, friction: -1 }), () => robot.setSolverIterations(4097),
        () => robot.setOutputDirectory("x".repeat(4097)), () => robot.setOutputDirectory("a\0b")]) {
        assert.throws(refused, RangeError);
    }
    assert.equal(robot.partName(2), "first");
    assert.equal(robot.outputPaths()[0], "out/flight_limb0.dat");
    assert.equal(JSON.stringify(robot.motors()), motors);
    assert.equal(JSON.stringify(robot.state()), JSON.stringify(JSON.parse(state)[0]));
}

{
    const groups = [["wheels", -1.213], ["limbs", -1.148], ["sled", -0.297], ["chassis", -0.118]]
        .flatMap(([group, top]) => [[over, group, top], [mul(over, tilt), group, top]]).concat([[tilt, "chassis", -0.233]]);
    const expected = rows(1), worst = [0, 0];
    for (const [variant, [rotation, group, height]] of groups.entries()) {
        const robot = await createRoboSimian(module, { rotation });
        robot.setSledMesh(sled);
        robot.enableCollision(ROBOSIMIAN_COLLISION[group]);
        assert.deepEqual([robot.contacts(), robot.reportContacts()], [[], []]);
        robot.addFloor({ height, friction: 0.8 });
        const pairs = robot.contacts(), names = robot.reportContacts();
        const reference = expected.filter(v => v[1] === variant);
        assert.deepEqual(pairs.map(p => [p.first, p.second]), reference.map(v => [v[2], v[3]]));
        const kind = Number(group === "sled");
        near(group, pairs.map(p => p.distance), reference.map(v => v[5]), kind ? 3.5e-5 : 2e-6, worst, kind);
        // The floor is no part of the robot.
        assert.equal(new Set(names.map(String)).size, reference.filter(v => v[5] < 0).length);
        assert.ok(names.every(n => n.includes("other")));
    }
    console.log(`robot-robosimian-rig contacts: ${expected.length} pairs, largest errors ${worst}`);
}

for (const [kind, friction, bounds] of [[2, 0.6, [1e-7, 1e-4, 0.1]], [6, 0.1, [7.49e-5, 1.26e-2, 1410]]]) {
    const robot = await createRoboSimian(module, { rotation: mul(over, tilt) });
    robot.setSledMesh(sled);
    if (kind === 2) robot.useSmoothContacts();
    else {
        robot.setFrictionCoefficients(0.5, 0.25);
        robot.setSolverIterations(4096);
    }
    robot.addFloor({ height: -1.218, friction: Math.fround(friction) });
    for (const refused of [() => robot.useSmoothContacts(), () => robot.setSledMesh(sled), () => robot.addFloor({ height: -2 }),
        () => robot.addDirectDriveWheel("dd")]) {
        assert.throws(refused, RangeError);
    }
    const worst = [0, 0, 0], expected = rows(kind);
    for (const v of expected) {
        robot.step(1e-3);
        const chassis = robot.state().bodies[0], limbs = robot.limbs();
        const wheel = i => v.slice(15 + 6 * i);
        near("pose", [...chassis.position, ...sign(chassis.rotation, v.slice(5, 9))], v.slice(2, 9), bounds[0], worst, 0);
        near("angular velocity", chassis.angularVelocity, v.slice(12, 15), bounds[1], worst, 1);
        limbs.forEach((l, i) => near("wheel", l.wheelPosition, wheel(i).slice(0, 3), bounds[0], worst, 0));
        limbs.forEach((l, i) => near("force", l.wheelContactForce, wheel(i).slice(3, 6), bounds[2], worst, 2));
    }
    console.log(`robot-robosimian-rig ${kind === 2 ? "smooth" : "rigid"}: ${expected.length} samples, largest errors ${worst}`);
}

// The motor of wheel FR in angle mode: 100 and -100 rad/s, then setpoints that jump by up to 1.3 pi in a step.
const jumps = [0, 2.8, 0, -2.8, 1.2, -2.8, 1.5, 5];
for (const [kind, count, angle] of [[3, 90, (_, t) => 100 * t], [7, 90, (_, t) => -100 * t], [8, 40, i => jumps[Math.floor(i / 5)]]]) {
    const robot = await flying("angle"), worst = [0], expected = rows(kind);
    assert.equal(expected.length, count);
    expected.forEach((v, i) => {
        const { time } = robot.state();
        robot.activate("FR", 7, time, angle(i, time));
        robot.step(1e-3);
        const { bodies } = robot.state();
        near("turns", [...bodies[0].position, ...sign(bodies[11].rotation, v.slice(5, 9)), robot.motorAngles().angles[0][7]],
            v.slice(2), 1e-10, worst, 0);
    });
    if (kind < 8) assert.ok(Math.abs(expected.at(-1)[9]) > 8.8);
    console.log(`robot-robosimian-rig turns, kind ${kind}: ${count} samples, largest error ${worst}`);
}

{
    const robot = await flying("speed"), worst = [0], expected = rows(4);
    const pose = { position: [-0.42943, -0.19252, 0.0638], rpy: [0, 1.5708, -1.5708] };
    assert.throws(() => robot.addDirectDriveWheel("dd", { position: [NaN, 0, 0] }), RangeError);
    assert.equal(robot.parts().length, 42);
    robot.addDirectDriveWheel("dd", pose);
    assert.equal(robot.partName(42), "dd");
    assert.equal(robot.links().at(-1).kind, "revolute");
    robot.enableCollision(ROBOSIMIAN_COLLISION.none);
    robot.setChassisAngularVelocity([1, 0, 0]);
    for (const v of expected) {
        robot.step(1e-3);
        const b = robot.state().bodies[42];
        near("direct drive", [robot.parts()[42].mass, ...b.position, ...sign(b.rotation, v.slice(6, 10)), ...b.velocity, ...b.angularVelocity],
            v.slice(2), 1e-9, worst, 0);
    }
    console.log(`robot-robosimian-rig direct drive: ${expected.length} samples, largest error ${worst}`);
}

// Sizes: the largest text of a sled mesh is accepted and one byte more is refused, within 96 MiB for each call.
{
    let memory;
    const instantiate = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        const result = await instantiate(...args);
        memory = (result.exports ?? result.instance.exports).memory;
        return result;
    };
    const robot = await createRoboSimian(module);
    WebAssembly.instantiate = instantiate;
    const padded = `${sled}\n#`.padEnd((4 << 20) - 1, "x") + "\n";
    robot.setSledMesh(padded);
    assert.throws(() => robot.setSledMesh(`${padded}\n`), RangeError);
    robot.setSledMesh(sled);
    assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
    console.log(`robot-robosimian-rig sled mesh of 4 MiB: memory ${memory.buffer.byteLength >> 20} MiB`);
}
