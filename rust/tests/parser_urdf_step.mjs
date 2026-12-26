// Replay rust/tests/parser-urdf-step.csv (src/tests/rust/parser-urdf-step.sh) through createUrdfParser in Wasm: the
// body poses (the masses are compared in parser_urdf_step.rs) and links of the compiled ChParserURDF and 20 steps of its system for every joint and actuation type.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { URDF_ACTUATION_TYPES, createUrdfParser } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const text = await read("parser-urdf-step.urdf");
const rows = (await read("parser-urdf-step.csv")).trimEnd().split("\n").map(line => line.split(","));
const TYPES = ["revolute", "continuous", "prismatic", "planar", "floating", "fixed"];
const ROOT_INERTIA = `<inertial><origin xyz="0.02 0.01 -0.1" rpy="0 0 0.3"/><mass value="6"/>
    <inertia ixx="0.1" ixy="0.01" ixz="0" iyy="0.12" iyz="0" izz="0.15"/></inertial>`;
// The bounds of parser_urdf_step.rs.
const FRAMES = 1e-14, STEPS = 2e-11, MOTOR = 1e-13;

const multiply = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const conjugate = ([w, x, y, z]) => [w, -x, -y, -z];
const rotate = (q, v) => multiply(multiply(q, [0, ...v]), conjugate(q)).slice(1);
const about = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const like = (q, r) => q.reduce((s, v, i) => s + v * r[i], 0) < 0 ? q.map(v => -v) : q;
const worst = (actual, expected) => {
    assert.equal(actual.length, expected.length);
    return Math.max(...actual.map((v, i) => Math.abs(v - expected[i])));
};
const LAWS = [{ kind: "sine", amplitude: 0.05, frequencyHz: 3, phase: 0.2, shift: -0.01 },
    { kind: "ramp", intercept: 0.5, slope: 20 }, { kind: "sine", amplitude: 3, frequencyHz: 5, phase: 0.7, shift: 0.4 }];
const rootPose = { position: [0.1, -0.2, 0.5], rotation: multiply(about([1, 0, 0], 0.2), about([0, 0, 1], 0.4)) };

let parser, world, actuation, prismatic, done, frames = 0, steps = 0, motors = 0, compared = 0;
const ends = new Map();
const inertial = name => parser.model.links.find(l => l.name === name).inertial?.origin.rotation ?? [1, 0, 0, 0];
const axes = name => multiply(world.referenceFrame(parser.body(name)).orientation, inertial(name));
for (const f of rows) {
    const from = i => f.slice(i).map(Number);
    if (f[0] === "case") {
        const [, kind, motor, free, , fixes] = from(1);
        const robot = text.replace('<link name="base">ROOT', `<link name="base">${free ? ROOT_INERTIA : ""}`)
            .replace('type="TYPE"', `type="${TYPES[kind]}"`);
        parser = await createUrdfParser(module, robot, { compiledQuirks: fixes === 0 });
        parser.setRootInitPose(rootPose);
        actuation = motor;
        prismatic = kind === 2;
        if (motor >= 0) parser.setAllJointsActuationType(URDF_ACTUATION_TYPES[motor]);
        assert.equal(parser.world, null);
        parser.populate({ gravity: [0, 0, -9.81] });
        world = parser.world;
        world.setNsc(null);
        world.setJointSolver("chrono-psor");
        world.setChronoPsorSettings({ maxIterations: 20000, tolerance: 0 });
        world.setMaxPenetrationRecoverySpeed(0.6);
        done = 0;
    } else if (f[0] === "body") {
        const id = parser.body(f[2]), v = from(5), state = world.state(id);
        assert.equal(world.bodyTag(id), Number(f[3]));
        frames = Math.max(frames, worst(state.position, v.slice(7, 10)), worst(like(axes(f[2]), v.slice(10, 14)), v.slice(10, 14)));
    } else if (f[0] === "link") {
        const link = parser.link(f[2]);
        assert.deepEqual(link.bodies, [parser.body(f[4]), parser.body(f[5])]);
        assert.equal(parser.motor(f[2]) !== null, link.actuation !== null);
        link.bodies.forEach((body, side) => {
            const v = from(6 + 7 * side).slice(0, 7), base = world.referenceFrame(body);
            const q = conjugate(base.orientation);
            const local = [...rotate(q, link.position.map((p, i) => p - base.position[i])),
                ...like(multiply(q, link.rotation), v.slice(3))];
            frames = Math.max(frames, worst(local, v));
            if (f[2] === "hinge") ends.set(side, { body, position: local.slice(0, 3), rotation: local.slice(3) });
        });
    } else if (f[0] === "step") {
        const step = Number(f[2]), id = parser.body(f[3]), v = from(4);
        if (step === 0) {
            world.setVelocity(id, v.slice(7, 10));
            world.setAngularVelocity(id, rotate(axes(f[3]), v.slice(10)));
            if (f[3] === "hand" && actuation >= 0) parser.setMotorFunction("hinge", LAWS[actuation]);
        }
        for (; done < step; done++) world.step(2e-3);
        const state = world.state(id), q = axes(f[3]);
        const now = [...state.position, ...like(q, v.slice(3, 7)), ...state.velocity,
            ...rotate(conjugate(q), state.angularVelocity)];
        steps = Math.max(steps, worst(now, v));
    } else {
        // GetMotorPos or GetMotorAngle of frame 1 in frame 2.
        assert.equal(f[0], "motor");
        const [first, second] = [0, 1].map(side => {
            const { body, position, rotation } = ends.get(side), base = world.referenceFrame(body);
            return { position: rotate(base.orientation, position).map((v, i) => v + base.position[i]),
                rotation: multiply(base.orientation, rotation) };
        });
        const back = conjugate(second.rotation), q = multiply(back, first.rotation);
        const value = prismatic ? rotate(back, first.position.map((v, i) => v - second.position[i]))[2]
            : 2 * Math.atan2(q[3], q[0]);
        motors = Math.max(motors, worst([value], from(3)));
    }
    compared++;
}
console.log(`${compared} rows, largest difference ${frames} for the frames, ${steps} for the steps and ${motors} for the motors`);
assert.equal(compared, rows.length);
assert.ok(frames <= FRAMES && steps <= STEPS && motors <= MOTOR);
// The comparison sees a change of one value above the bound.
assert.ok(worst([1, 2], [1, 2 + 2 * STEPS]) > STEPS);
