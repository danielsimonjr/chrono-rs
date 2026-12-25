// Default constructors and setters of the industrial kinematics, of TrajectoryInterpolator and of ChRobotActuation
// through WebAssembly, against compiled C++. The cases are listed in src/tests/rust/robot-setup.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createJointTrajectory, createNumericalArm, createPoseTrajectory, createRobotActuation, createScara,
    createSphericalArm } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const table = new Map();
for (const line of (await readFile(new URL("robot-setup.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const [id, , value] = line.split(",").map(Number);
    if (!table.has(id)) table.set(id, []);
    table.get(id).push(value);
}
let largest = 0;
function compare(id, actual, tolerance = 1e-12) {
    const expected = table.get(id);
    assert.equal(actual.length, expected.length, `case ${id}`);
    actual.forEach((value, i) => {
        const error = Math.abs(value - expected[i]);
        assert.ok(error <= tolerance, `case ${id} value ${i}: ${value} vs ${expected[i]}`);
        if (id !== 26) largest = Math.max(largest, error);
    });
}
const seven = ({ position, rotation }) => [...position, ...rotation];
const text = message => [...message].map(c => c.charCodeAt(0));
const sized = message => [message.length, ...text(message)];

// Quaternion products in WXYZ order.
const mul = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const about = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const turn = (q, p) => mul(mul(q, [0, ...p]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const baseTurn = mul(about([0, 0, 1], 0.625), about([1, 0, 0], -0.375));
const moved = ({ position, rotation }) => ({ position: turn(baseTurn, position).map((v, i) => v + [-0.75, 0.125, 1][i]),
    rotation: mul(baseTurn, rotation) });
const plain = position => ({ position, rotation: [1, 0, 0, 0] });

const quarter = Math.PI / 2;
{
    const [h, a, b, c] = [0.18, 0.25, 0.317, 0.258];
    const [x, y, z] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(axis => about(axis, quarter));
    const tcp = mul(x, [0, 0, 0, 1]);
    const frames = [{ position: [0, 0, 0], rotation: [x[0], -x[1], 0, 0] }, plain([0, h, 0]), plain([0, h + a, 0]),
        { position: [0, h + a, 0], rotation: mul(y, z) }, { position: [b, h + a, 0], rotation: z },
        { position: [b, h + a, 0], rotation: tcp }, { position: [b, h + a - c, 0], rotation: tcp }];
    const zero = Array(6).fill(0), q = [0.25, -0.5, 0.375, 0.75, -0.625, 0.125];
    const flags = arm => [arm.state().joints, Number(arm.state().verbose)];
    for (const quirks of [true, false]) {
        const arm = await createSphericalArm(module);
        compare(0, [...flags(arm), ...seven(arm.forward(zero))]);
        assert.deepEqual(arm.state(), { joints: 0, verbose: false, verticalAngles: [0, 0], lengths: [0, 0, 0, 0] });
        assert.throws(() => arm.inverse(frames[0]), RangeError);
        arm.setCompiledQuirks(quirks);
        arm.setupCoords(frames);
        arm.setupGeomData([0, quarter], [h, a, b, c]);
        arm.setVerbose(true);
        if (quirks) compare(1, [...flags(arm), ...seven(arm.forward(zero)), ...seven(arm.link(q, 6))]);
        else assert.deepEqual([arm.state().joints, arm.forward(q)], [6, arm.link(q, 6)]);
    }
    const made = await createSphericalArm(module, { frames, verticalAngles: [0.5, 0.5], lengths: [1, 1, 1, 1] });
    made.setupCoords(frames.map(moved));
    made.setupGeomData([0, quarter], [h, a, b, c]);
    const tool = made.forward(q);
    compare(2, [made.state().joints, ...seven(tool), ...made.inverse(tool)]);
    const before = [made.state(), made.absoluteFrames()];
    assert.throws(() => made.setupCoords(frames.slice(1)), RangeError);
    assert.throws(() => made.setupGeomData([0, NaN], [h, a, b, c]), RangeError);
    assert.throws(() => made.setupGeomData([0, 0], [h, 0, b, c]), RangeError);
    assert.throws(() => made.setVerbose(1), RangeError);
    assert.deepEqual([made.state(), made.absoluteFrames()], before);
}
{
    const lengths = [0.5, 1, 0.75, 0.25, 0.125], q = [0.25, 0.5, 0.125, 0.0625];
    const frames = [[0, 0, 0], [1, 0, 0], [1.75, 0, 0], [1.75, 0, -0.25], [1.875, 0, -0.25]].map(plain);
    const robot = await createScara(module);
    const { joints, verbose } = robot.state();
    compare(10, [joints, Number(verbose), ...seven(robot.forward([0, 0, 0, 0]))]);
    assert.deepEqual(robot.state(), { joints: 0, verbose: false, rightElbow: true, lengths: [0, 0, 0, 0, 0] });
    assert.throws(() => robot.inverseSelected(frames[4]), RangeError);
    robot.setCompiledQuirks(true);
    robot.setupCoords(frames);
    robot.setupGeomData(lengths);
    compare(11, [robot.state().joints, ...seven(robot.forward(q))]);
    for (const quirks of [true, false]) {
        const made = await createScara(module, { frames, lengths: [1, 1, 1, 1, 1] });
        made.setCompiledQuirks(quirks);
        made.setupCoords(frames.map(moved));
        made.setupGeomData(lengths, false);
        made.setVerbose(true);
        const tool = made.forward(q);
        if (quirks) {
            compare(12, [made.state().joints, ...seven(tool), ...made.inverseSelected(tool)]);
            const fresh = await createScara(module, { frames: frames.map(moved), lengths });
            fresh.setCompiledQuirks(true);
            fresh.setupGeomData(lengths, false);
            compare(13, [fresh.state().joints, ...seven(fresh.forward(q)), ...fresh.inverseSelected(tool)]);
        } else {
            seven(made.forward(made.inverseSelected(tool))).forEach((v, i) =>
                assert.ok(Math.abs(v - seven(tool)[i]) < 1e-12, `${v} vs ${seven(tool)[i]}`));
        }
        assert.deepEqual(made.inverseSelected(tool), made.inverse(tool, false));
        assert.throws(() => made.setupGeomData([1, 0, 1, 1, 1]), RangeError);
        assert.throws(() => made.setupCoords([]), RangeError);
        assert.deepEqual(made.state(), { joints: 4, verbose: true, rightElbow: false, lengths });
    }
}
{
    const frames = [[0, 0, 0], [1, 0, 0], [1.5, 0.5, 0], [1.75, 0.5, 0]].map(plain), q = [0.25, -0.5, 0.375];
    const arm = await createNumericalArm(module);
    compare(20, [arm.dof, Number(arm.verbose)]);
    arm.setCompiledQuirks(true);
    arm.setupCoords(frames);
    compare(21, [arm.dof, ...seven(arm.forward([]))]);
    arm.setCompiledQuirks(false);
    arm.setupCoords(frames);
    assert.equal(arm.dof, 3);
    const made = await createNumericalArm(module, frames);
    made.setupCoords(frames.map(moved));
    compare(22, [made.dof, ...seven(made.forward(q))]);
    assert.throws(() => made.setupCoords(frames.slice(3)), RangeError);
    assert.equal(made.dof, 3);
    const messages = { revertToSeed: "max number of IK iterations reached, revert to initial solution",
        fallback: "max number of IK iterations reached, fallback to substeps method",
        substepsFailed: "failed IK substeps method, revert to initial solution" };
    const print = warnings => warnings.map(w => `WARNING: ${messages[w]}\n`).join("");
    [[0, true], [4, true], [4, false]].forEach(([substeps, verbose], i) => {
        arm.setVerbose(verbose);
        assert.equal(arm.verbose, verbose);
        const { converged, joints, warnings } = arm.inverseOrSeed(plain([9, 0, 0]), [0, -0.25, 0],
            { tolerance: 1e-8, maxIterations: 8, substeps });
        assert.equal(converged, false);
        compare(23 + i, joints, 0);
        compare(33 + i, sized(print(warnings)), 0);
    });
    // As compiled, a solution that needs the last allowed correction gives the seed.
    const target = arm.forward(q), limited = [];
    const least = [false, true].map(quirks => {
        arm.setCompiledQuirks(quirks);
        const runs = [1, 2, 3, 4, 5, 6, 7, 8].map(maxIterations =>
            arm.inverseOrSeed(target, [0, -0.25, 0], { tolerance: 1e-8, maxIterations, substeps: 0 }));
        if (quirks) limited.push(...runs.flatMap(run => [...run.joints]));
        return runs.findIndex(run => run.converged);
    });
    compare(27, limited, 1e-8);
    assert.equal(least[1], least[0] + 1);
    const single = await createNumericalArm(module, [plain([0, 0, 0]), plain([0, 0, 0])]);
    single.setVerbose(true);
    const result = single.inverseOrSeed(single.forward([2.4]), [0], { tolerance: 1e-8, maxIterations: 3, substeps: 24 });
    assert.equal(result.converged, true);
    compare(26, result.joints, 1e-8);
    compare(36, sized(print(result.warnings)), 0);
}
const times = path => [path.duration, path.durations.length, path.cumulative.length, ...path.durations, ...path.cumulative];
function rejectTimes(path) {
    const before = times(path);
    for (const bad of [0, -1, NaN, Infinity]) {
        assert.throws(() => path.setTotalMotionTime(bad), RangeError);
        assert.throws(() => path.setDurations([1, bad, 1]), RangeError);
    }
    assert.throws(() => path.setDurations([1, 1]), RangeError);
    assert.deepEqual(times(path), before);
}
for (const compiledQuirks of [true, false]) {
    const path = await createJointTrajectory(module, { compiledQuirks });
    compare(40, times(path));
    assert.throws(() => path.evaluate(0), RangeError);
    path.setup({ duration: 8, waypoints: [[1, -2], [4, 2], [4, 0], [2, 1]], law: "poly345" });
    path.setTotalMotionTime(5);
    path.setDurations([1, 2, 3]);
    compare(41, [...times(path), ...[0, 2.5, 5.5, 7.75].flatMap(t => path.evaluate(t))]);
    rejectTimes(path);
    const next = { duration: 2, waypoints: [[0, 0], [1, -1], [3, 1]], durations: [1.5, 0.5] };
    path.setup(next);
    if (compiledQuirks) {
        compare(42, [...times(path), ...[0.5, 1.75, 5.5, 8.5, 9.75, 10].flatMap(t => path.evaluate(t))]);
    } else {
        const fresh = await createJointTrajectory(module, next);
        assert.deepEqual(times(path), times(fresh));
        assert.deepEqual(path.evaluate(1.75), fresh.evaluate(1.75));
    }
}
{
    const waypoints = [plain([0, 0, 0]), { position: [1, 0, 0], rotation: [0.8, 0.6, 0, 0] },
        { position: [1, 2, 0], rotation: [0.5, 0.5, 0.5, -0.5] }, { position: [1, 2, -2], rotation: [-0.6, 0, 0.8, 0] }];
    const path = await createPoseTrajectory(module);
    compare(50, times(path));
    assert.deepEqual([path.positions(), path.rotations()], [[], []]);
    assert.throws(() => path.positionAt(0), RangeError);
    [["line", "bspline1"], ["bspline2", "bspline2"], ["bezier", "squad"]].forEach(([position, rotation], i) => {
        path.setup({ duration: 5, waypoints, position, rotation, law: "poly345" });
        if (i === 0) {
            path.setTotalMotionTime(7);
            path.setDurations([1, 2, 3]);
            compare(51, [...times(path), ...path.positions().flat(), ...path.rotations().flat()]);
            rejectTimes(path);
        }
        compare(52 + i, [0, 0.75, 2.5, 3.25, 4.875].flatMap(t => {
            const u = path.parameter(t);
            return [...path.positionAt(u), ...path.rotationAt(u)];
        }));
        assert.throws(() => path.rotationAt(NaN), RangeError);
    });
}
for (const verbose of [true, false]) {
    const act = await createRobotActuation(module, { motors: 1, start: "0 0.5\n0.5 1\n", cycle: "0 1\n0.75 2\n1.5 1\n",
        repeat: true, offsets: [0.25, 0.5] });
    act.setVerbose(verbose);
    let lines = "";
    const phases = [];
    for (let i = 0; i <= 24; i++) {
        const { change, phase } = act.update(i / 8 + 1 / 3);
        phases.push(phase);
        const line = act.message();
        assert.equal(line !== null, verbose && change !== null);
        if (line !== null) lines += `${line}\n`;
    }
    compare(verbose ? 60 : 62, sized(lines), 0);
    // GetPhaseAsString gives capitalized names: those of the run, then the five phases in the order of their numbers.
    const names = String.fromCharCode(...table.get(61)).trim().toLowerCase().split("\n");
    assert.deepEqual([names.length, phases], [30, names.slice(0, 25)]);
    names.slice(25).forEach(phase => act.setPhase(phase));
    assert.throws(() => act.setVerbose("yes"), RangeError);
}
console.log(`robot setup: ${[...table.values()].flat().length} values, largest ${largest.toExponential(1)}`);
