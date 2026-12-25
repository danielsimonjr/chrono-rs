// Replay robot-industrial.csv through Wasm: the industrial robots with their motors on a rigid-body system. The bounds are
// those of robot_industrial.rs, declared before the comparison.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createIndustrialRobot } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-industrial.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const of = (kind, run) => rows.filter(r => r[0] === kind && r[1] === run);

const LENGTHS = [0.18, 0.25, 0.317, 0.258], SCARA = [0.5, 0.375, 0.25, 0.125, 0.0625];
const about = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
const times = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const base = { position: [0.125, -0.5, 1.25], rotation: times(about([1, 0, 0], 0.5), about([0, 1, 0], -0.375)) };
const second = { position: [-0.25, 0.375, 0.5], rotation: about([0, 0, 1], 0.25) };
const world = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const load = { name: "load", mass: 2.75, inertia: [0.04, 0.065, 0.085], position: [0.5, -0.25, 0.125], rotation: about([1, 0, 0], 0.25), fixed: true };
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const gap = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));
const distance = (a, b) => Math.max(gap(a.position, b.position), Math.min(gap(a.rotation, b.rotation), gap(a.rotation, b.rotation.map(v => -v))));

// The bounds of robot_industrial.rs, from the tolerance of the joint solver over 90 steps.
const rate = 1e-9, angle = 90 * 1e-10 / 256;
const bounds = [angle, rate, 2 * 256 * rate, 20 * 256 * rate, angle];
const worst = [0, 0, 0, 0, 0];
let samples = 0;

function command(t, n) {
    const amplitude = [0.5, 0.25, -0.375, 0.625, 0.375, -0.5];
    return Array.from({ length: n }, (_, i) => n === 4 && i > 1 ? 0 : amplitude[i] * Math.sin((i % 2 ? 2 : 3) * 2 * Math.PI * t) + 0.25 * t);
}

function compare(robot, other, row) {
    const s = robot.state(), n = s.position.length;
    const error = (group, e) => {
        worst[group] = Math.max(worst[group], e);
        assert.ok(e <= bounds[group], `run ${row[1]} step ${row[2]} group ${group}: ${e}`);
    };
    [s.position, s.velocity, s.acceleration, s.force, s.encoder].forEach((values, k) =>
        error(k === 4 ? 0 : k, gap(values, row.slice(4 + k * n, 4 + (k + 1) * n))));
    const poses = row.slice(4 + 5 * n);
    error(4, distance(s.tool, frame(poses)));
    error(4, distance(robot.systemBodies()[other], frame(poses.slice(7))));
    assert.ok(Math.abs(s.time - row[3]) < 1e-12);
    samples++;
}

function drive(robot, run, held) {
    const n = robot.motorRoles.length;
    for (const row of of(0, run).filter(r => r[2] < 100)) {
        const step = row[2], t = robot.state().time;
        if (held !== undefined) {
            if (step === 20) robot.attachBody(held, robot.getEndEffector(), robot.getMarkerTCP());
            if (step === 40) robot.detachBody(held);
            if (step === 60) robot.setMotorsDisabled(true);
            if (step === 70) {
                robot.setMotorsDisabled(false);
                robot.setSetpoints(robot.getMotorsPos(), t);
            }
            assert.equal(robot.isBodyAttached(), step >= 20 && step < 40);
            assert.equal(robot.getMotorsDisabled(), step >= 60 && step < 70);
        }
        if (held === undefined || step < 60) robot.setSetpoints(command(t, n), t);
        robot.step(1 / 256);
        robot.updateEncoder();
        assert.deepEqual(robot.getEncoderReading(), robot.state().encoder);
        compare(robot, held ?? robot.getBase(), row);
    }
}

function layout(robot, run, bound = 1e-11) {
    const expected = of(2, run), bodies = robot.systemBodies(), ids = robot.bodies(), markers = robot.markers();
    assert.equal(ids.length, expected.length);
    expected.forEach((r, i) => {
        assert.ok(Math.abs(bodies[ids[i]].mass - r[3]) < 1e-15);
        assert.ok(distance(bodies[ids[i]], frame(r.slice(4))) < bound, `run ${run} body ${i}`);
    });
    assert.equal(markers.length, of(3, run).length);
    of(3, run).forEach((r, i) => assert.ok(distance(markers[i], frame(r.slice(3))) < bound, `run ${run} marker ${i}`));
    for (const r of of(4, run)) {
        assert.ok(Math.abs(robot.getMass() - r[2]) < 1e-14);
        assert.ok(gap(robot.getLengths(), r.slice(3)) < 1e-14);
    }
}

for (const run of [0, 1]) {
    const robot = await createIndustrialRobot(module, { lengths: LENGTHS, base, bodies: run ? [load] : [], compiledQuirks: true });
    robot.bodies().slice(1).forEach((body, i) => robot.setMassProperties(body, 0.5 + 0.25 * i, [1, 1, 1]));
    layout(robot, run);
    drive(robot, run, run ? 0 : undefined);
}
{
    const robot = await createIndustrialRobot(module, { kind: "scara", lengths: SCARA, compiledQuirks: true });
    layout(robot, 2);
    drive(robot, 2);
}

// The bodies and markers that the generator copies from a procedural robot.
function imported(source, names, first, withBase) {
    const bodies = [{ name: "SLDW_GROUND", mass: 1, fixed: true }], all = source.systemBodies();
    source.bodies().forEach((id, i) => {
        if (i || withBase) bodies.push({ name: `${names[i]}-1`, mass: 0.5 + 0.25 * i, inertia: [0.0625 + 0.03125 * i, 0.125, 0.09375],
            position: all[id].position, rotation: about([0, 1, 0], 0.125 * i), fixed: i === 0 });
    });
    const markers = source.markers();
    return { bodies, markers: markers.map(({ position, rotation }, i) => (
        { name: i + 1 === markers.length ? "MARKER_TCP" : `MARKER_${i + first}`, position, rotation })) };
}
const six = ["base", "shoulder", "biceps", "elbow", "forearm", "wrist", "end_effector"];
const procedural = await createIndustrialRobot(module, { lengths: LENGTHS });
for (const run of [3, 5]) {
    const names = six.map((n, i) => run === 3 && i === 1 ? "turret" : n);
    const assembly = imported(procedural, names, 1, run === 3);
    const robot = await createIndustrialRobot(module, { ...assembly, base, id: 7, bodyNames: run === 5 ? names.slice(1) : names });
    layout(robot, run);
    assert.equal(robot.bodyName(robot.body("shoulder")), "robot7_shoulder");
    assert.equal(robot.bodyName(robot.getGround()), "robot7_ground");
    assert.equal(robot.markers()[0].name, "robot7_MARKER_1");
    assert.equal(robot.getGround() === robot.getBase(), run === 5);
    robot.add1dShapes();
    robot.add3dShapes(0.05);
    assert.deepEqual(robot.visualShapes(), []);
    robot.setCompiledQuirks(true);
    drive(robot, run);
}
{
    const up = { position: [0, 0, 0], rotation: [Math.SQRT1_2, Math.SQRT1_2, 0, 0] };
    const names = ["base", "biceps", "forearm", "screw", "end_effector"];
    const source = await createIndustrialRobot(module, { kind: "scara", lengths: SCARA, base: up });
    const robot = await createIndustrialRobot(module, { kind: "scara", ...imported(source, names, 0, true), id: 2, compiledQuirks: true,
        base: { position: [0.25, 0.5, -0.125], rotation: [Math.SQRT1_2, -Math.SQRT1_2, 0, 0] } });
    layout(robot, 4);
    assert.equal(robot.markers()[4].name, "robot2_MARKER_TCP");
    drive(robot, 4);
}
{
    const robot = await createIndustrialRobot(module, { lengths: LENGTHS, compiledQuirks: true });
    drive(robot, 6);
    robot.setCompiledQuirks(false);
    robot.setBaseFrame(base);
    layout(robot, 6, bounds[4]);
    assert.ok(distance(robot.state().baseFrame, base) === 0);
    robot.setCompiledQuirks(true);
    robot.setBaseFrame(second);
    layout(robot, 7, bounds[4]);
    drive(robot, 7);
}

let taught = 0;
for (const run of [10, 11, 12, 13, 14, 15]) {
    const [row] = of(1, run), target = frame(row.slice(4));
    const start = async compiledQuirks => {
        const robot = await createIndustrialRobot(module, { lengths: LENGTHS, base, bodies: run === 13 ? [load] : [], compiledQuirks });
        if (run === 13) robot.attachBody(0, robot.getEndEffector(), robot.getMarkerTCP());
        if (run === 15) {
            // The efforts of the table are the compiled ones.
            robot.setCompiledQuirks(true);
            drive(robot, run);
            robot.setCompiledQuirks(compiledQuirks);
        }
        return robot;
    };
    const robot = await start(true);
    assert.equal(robot.setPoseTCP(target, row[3]), { 0: "notConverged", 1: "success", 2: "absTolResidual" }[row[2]] ?? "absTolUpdate");
    const s = robot.state();
    taught = Math.max(taught, distance(s.tool, frame(row.slice(11))), gap(s.position, row.slice(18, 24)), gap(s.setpoints, row.slice(24)));
    assert.ok(taught < 1e-10, `run ${run}: ${taught}`);
    for (const r of of(0, run).filter(r => r[2] > 100)) {
        robot.step(1 / 256);
        robot.updateEncoder();
        compare(robot, run === 13 ? 0 : robot.getBase(), r);
    }
    // By default the arm holds the pose.
    const exact = await start(false);
    exact.setPoseTCP(target, 20);
    assert.ok(exact.motionFunctions().every(f => f.rate === 0));
    for (let i = 0; i < 20; i++) exact.step(1 / 256);
    assert.ok(distance(exact.getMarkerTCP(), target) < 1e-6);
}

let wrapped = 0;
{
    const robot = await createIndustrialRobot(module, { lengths: LENGTHS });
    const expected = rows.filter(r => r[0] === 5);
    for (let i = 1; i <= 80; i++) {
        robot.setSetpoints([0.1 * i, -0.05 * i, 0, 0.1 * i, 0, -0.1 * i], robot.state().time);
        robot.step(1 / 64);
        const row = expected.find(r => r[1] === i);
        if (!row) continue;
        const angles = robot.getMotorsPos(), limited = robot.getMotorsPos(true);
        assert.ok(limited.every((a, j) => Math.abs(a) <= Math.PI && Math.abs(Math.sin(a) - Math.sin(angles[j])) < 1e-14));
        robot.setCompiledQuirks(true);
        wrapped = Math.max(wrapped, gap(angles, row.slice(2, 8)), gap(robot.getMotorsPos(true), row.slice(8)));
        robot.setCompiledQuirks(false);
        assert.ok(wrapped < angle, `step ${i}: ${wrapped}`);
    }
    assert.equal(expected.length, 10);
}

// Roles, motors and the travel of the SCARA, which the compiled class cannot move.
{
    const robot = await createIndustrialRobot(module, { kind: "scara", lengths: SCARA });
    assert.deepEqual([robot.body("screw"), robot.getBase(), robot.getEndEffector(), robot.getGround()], [3, 0, 4, null]);
    assert.deepEqual([robot.motor("base_biceps"), robot.motor("forearm_screw_transl")], [0, 3]);
    assert.deepEqual(robot.motors()[3], { outer: 3, inner: 2, travel: true });
    assert.deepEqual(robot.marker("TCP"), robot.getMarkerTCP());
    const y = robot.getMarkerTCP().position[1];
    robot.setSetpoints([0, 0, 0, 0.0625], 0);
    for (let i = 0; i < 40; i++) robot.step(1 / 256);
    assert.ok(Math.abs(Math.abs(robot.getMarkerTCP().position[1] - y) - 0.0625) < 1e-8);
    assert.throws(() => robot.setCompiledQuirks(true), RangeError);
}

// The default constructors.
for (const [kind, count] of [["sixAxis", 4], ["scara", 5]]) {
    const robot = await createIndustrialRobot(module, { kind });
    assert.deepEqual([robot.getBase(), robot.getEndEffector(), robot.getMarkerTCP(), robot.body("forearm"), robot.marker("TCP")], Array(5).fill(null));
    assert.deepEqual([robot.bodies(), robot.markers(), robot.motors(), robot.motionFunctions(), robot.systemBodies()], Array(5).fill([]));
    assert.deepEqual([robot.getLengths(), robot.getMass(), robot.getMotorsPos()], [Array(count).fill(0), 0, []]);
    for (const call of [() => robot.setPoseTCP(world), () => robot.setSetpoints([1], 0), () => robot.attachBody(0, 0, world)])
        assert.throws(call, RangeError);
}

// Rejections keep the state.
{
    const robot = await createIndustrialRobot(module, { lengths: LENGTHS });
    robot.setGravity([0, 0, -9.81]);
    const box = robot.addBody(load);
    robot.setSetpoints(0.125, 0.5);
    assert.deepEqual(robot.motionFunctions(), Array(6).fill({ value: 0.125, rate: 0.25 }));
    const keep = () => JSON.stringify([robot.state(), robot.systemBodies(), robot.motors(), robot.isBodyAttached(), robot.visualShapes()]);
    const before = keep(), hand = robot.getEndEffector(), tool = robot.getMarkerTCP(), bent = { position: [0, 0, 0], rotation: [2, 0, 0, 0] };
    for (const call of [
        () => robot.setSetpoints([0, 0, 0, 0, 0], 1), () => robot.setSetpoints([0, 0, 0, 0, 0, NaN], 1), () => robot.setSetpoints(0, NaN),
        () => robot.step(0), () => robot.step(NaN), () => robot.setPoseTCP(bent), () => robot.setPoseTCP(tool, 0), () => robot.setPoseTCP(tool, 257),
        () => robot.setBaseFrame(bent), () => robot.attachBody(99, hand, tool), () => robot.attachBody(hand, box, tool),
        () => robot.attachBody(box, hand, bent), () => robot.detachBody(box), () => robot.setMassProperties(99, 1, [1, 1, 1]),
        () => robot.setMassProperties(1, 0, [1, 1, 1]), () => robot.setGravity([0, NaN, 0]), () => robot.addBody({ ...load, mass: 0 }),
        () => robot.addBody({ ...load, name: "" }), () => robot.addBody({ ...load, name: "n".repeat(257) }), () => robot.body("door"),
        () => robot.marker("door"), () => robot.motor("door"), () => robot.bodyName(99), () => robot.setMotorsDisabled(1),
    ]) assert.throws(call, RangeError, String(call));
    assert.equal(keep(), before);
    robot.addBody({ ...load, name: "n".repeat(256) });
    // Largest number of shapes and of bodies.
    for (let i = 0; i < 511; i++) robot.add3dShapes(0.05);
    assert.throws(() => robot.add3dShapes(0.05), RangeError);
    assert.equal(robot.visualShapes().length, 4088);
    for (let i = robot.systemBodies().length; i < 1024; i++) robot.addBody(load);
    assert.throws(() => robot.addBody(load), RangeError);
    assert.equal(robot.systemBodies().length, 1024);
    for (const options of [{ bodies: [load] }, { lengths: [1, 1, 1] }, { lengths: [0, 1, 1, 1] }, { lengths: LENGTHS, base: bent }, { lengths: LENGTHS, id: -1 },
        { kind: "delta", lengths: LENGTHS }, { lengths: LENGTHS, bodyNames: six }, { lengths: LENGTHS, other: 1 }, { markers: [] }])
        await assert.rejects(createIndustrialRobot(module, options), RangeError, JSON.stringify(options));
    const assembly = imported(procedural, six, 1, true);
    await assert.rejects(createIndustrialRobot(module, { ...assembly, markers: assembly.markers.slice(1) }), RangeError);
    await assert.rejects(createIndustrialRobot(module, { ...assembly, bodyNames: six.map(n => n === "elbow" ? "knee" : n) }), RangeError);
    await assert.rejects(createIndustrialRobot(module, { ...assembly, bodies: assembly.bodies.slice(1) }), RangeError);
    await assert.rejects(createIndustrialRobot(module, { ...assembly, base: { ...world, rotation: [0, 0, 0, 0] } }), RangeError);
    assert.ok(world.position.every(v => v === 0));
}
console.log(`robot-industrial: ${samples} samples, largest errors ${worst.map(v => v.toExponential(2)).join(" ")}, tool pose ${taught}, wrapped ${wrapped}`);
