// The driveline motors through WebAssembly: the tables and tolerances of motor_driveline.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";
import { about, add, qrot, scale } from "./common/link_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const DT = 5e-4, LIMITS = [1e-8, 1e-7, 1e-3];
const zero = [0, 0, 0], id = [1, 0, 0, 0];
const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const tilt = about(1, 2, 0, 0.5), off = qmul(about(1, 0, 0, 0.02), about(0, 0, 1, 0.3));
const hub = [0.1, 0.2, 0.3], pin = [-0.2, 0.1, 0.6];
const centers = [add(pin, [0.03, -0.04, 0.05]), add(pin, scale([0.1, 0.05, 0.2], -1))];
const scenes = [
    { x: [add(hub, [0.05, 0.02, 0.04]), zero], q: [about(1, 0, 0, 0.2), id], fixed: true,
      frames: [{ position: hub, rotation: tilt }, { position: hub, rotation: tilt }], v: [zero, zero], w: [zero, zero] },
    { x: centers, q: [about(0, 1, 0, 0.3), about(1, 1, 0, -0.4)],
      frames: [{ position: add(pin, qrot(tilt, [0, 0, 0.02])), rotation: qmul(tilt, off) }, { position: pin, rotation: tilt }],
      v: [[0.1, 0, 0], [0, 0.1, 0]], w: [[0.5, 0, 1], [0, 0.8, 0.3]] },
    { x: centers, q: [id, about(1, 0, 0, 0.3)],
      frames: [{ position: add(pin, [0.01, 0, 0]), rotation: qmul(tilt, off) }, { position: pin, rotation: tilt }],
      v: [[0.1, 0, 0], [0, 0.1, 0]], w: [[0.2, 0, 0.4], [0, 0.3, 0.3]] },
];
function rotation(system, a, b, [frameA, frameB], scene) {
    assert.throws(() => system.addRotationDriveline(a, a, frameA, frameB), RangeError);
    assert.throws(() => system.addRotationDriveline(a, b, frameA, frameB, { spindle: "prismatic" }), RangeError);
    assert.throws(() => system.addRotationDriveline(a, b, frameA, frameB, { inertia: [1, 0] }), RangeError);
    const motor = system.addRotationDriveline(a, b, frameA, frameB,
        { spindle: scene === 2 ? "oldham" : "revolute", inertia: [0.3, 0.4] });
    const outer = system.train.addShaft({ inertia: 0.02, torque: scene === 0 ? 14 : 3 });
    system.train.addPlanetary(motor.shafts[1], outer, motor.shafts[0], [-0.9, -0.1, 1]);
    return { ...motor, outer };
}
function linear(system, a, b, [frameA, frameB], scene) {
    assert.throws(() => system.addLinearDriveline(a, b, frameA, frameB, { direction: zero }), RangeError);
    assert.throws(() => system.addLinearDriveline(a, b, frameA, frameB, { guide: "oldham" }), RangeError);
    const motor = system.addLinearDriveline(a, b, frameA, frameB,
        { guide: scene === 2 ? "spherical" : "prismatic", direction: [1, 0, 0], inertia: [0.5, 0.7, 0.3] });
    const outer = system.train.addShaft({ inertia: 0.02, torque: 1.5 });
    system.train.addPlanetary(motor.shafts[1], outer, motor.shafts[0], [-1, -0.05, 1]);
    system.train.setTorque(motor.shafts[2], -1.5);
    return { ...motor, outer };
}
const motors = [
    { name: "rotation", build: rotation, table: "motor-rotation-driveline.csv" },
    { name: "linear", build: linear, table: "motor-linear-driveline.csv" },
];
for (const { name, build, table } of motors) {
    const rows = (await readFile(new URL(table, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    const worst = [0, 0, 0];
    for (const [scene, s] of scenes.entries()) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.80665]), { world, train } = system;
        system.world.setJointSolver("psor");
        const bodies = [0, 1].map(i => {
            const body = world.addBody({ mass: [2, 5][i], position: s.x[i], fixed: i === 1 && !!s.fixed });
            world.setInertia(body, [[0.05, 0.06, 0.1], [0.2, 0.15, 0.12]][i]);
            world.setOrientation(body, s.q[i]);
            if (i === 0 || !s.fixed) {
                world.setVelocity(body, s.v[i]);
                world.setAngularVelocity(body, s.w[i]);
            }
            return body;
        });
        const motor = build(system, ...bodies, s.frames, scene);
        assert.deepEqual([motor.joint, motor.shafts[0], motor.couplings[0]], [0, 0, 0]);
        let done = 0;
        for (const row of rows.filter(r => r[0] === scene)) {
            for (; done < row[1]; done++) system.step(DT);
            const states = bodies.map(body => world.state(body));
            const shafts = [...motor.shafts, motor.outer].map(i => train.state(i));
            const fields = [
                ...states.flatMap(b => [...[...b.position, ...b.orientation].map(v => [0, v]),
                    ...[...b.velocity, ...b.angularVelocity].map(v => [1, v])]),
                ...shafts.map(({ angle }) => [0, angle]), ...shafts.map(({ speed }) => [1, speed]),
                // The C++ getters give the opposite sign.
                ...motor.couplings.map(i => [2, -system.reaction(i)]),
            ];
            assert.equal(fields.length + 3, row.length);
            fields.forEach(([kind, value], i) => {
                const error = Math.abs(value - row[i + 3]);
                worst[kind] = Math.max(worst[kind], error);
                assert.ok(error <= LIMITS[kind], `${name} scene ${scene} step ${done} field ${i}: ${value} vs ${row[i + 3]}`);
            });
        }
    }
    console.log(`${name}: ${rows.length} rows, position ${worst[0].toExponential(2)}, speed ${worst[1].toExponential(2)}, reaction ${worst[2].toExponential(2)}`);
}

// GetNumCoordsPosLevel, GetNumConstraints, GetNumConstraintsBilateral and GetInnerShaft2RotDirection, exact.
{
    const rows = (await readFile(new URL("motor-driveline-queries.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, 7);
    const spins = [[0, 0, 1], [0, 2, 0], [0.3, -0.4, 1.2]], s = scenes[1];
    for (const row of rows) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.80665]), { world } = system;
        const bodies = [0, 1].map(i => world.addBody({ mass: [2, 5][i], position: s.x[i] }));
        const motor = row[0] === 1
            ? system.addLinearDriveline(...bodies, ...s.frames,
                { guide: ["free", "prismatic", "spherical"][row[1]], direction: spins[row[1]] })
            : system.addRotationDriveline(...bodies, ...s.frames,
                { spindle: ["free", "revolute", "cylindrical", "oldham"][row[1]] });
        assert.deepEqual([motor.numCoordsPosLevel, motor.numConstraints, motor.numConstraints], row.slice(2, 5));
        for (const coupling of motor.couplings) {
            if (row[0] === 1) assert.deepEqual(system.innerShaft2RotDirection(coupling), row.slice(5));
            else assert.throws(() => system.innerShaft2RotDirection(coupling), RangeError);
        }
        assert.throws(() => system.innerShaft2RotDirection(motor.couplings.at(-1) + 1), RangeError);
    }
    console.log(`queries: ${rows.length} rows exact`);
}
