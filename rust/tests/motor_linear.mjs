// ChLinkMotorLinearForce and ChLinkMotorLinearPosition, replayed from the CSV of motor_linear.rs.
// Positions and velocities within 1e-13, reactions and motor forces within 1e-10. The two
// marker columns at the end of each row are checked natively.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-linear.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
let worst = 0;
const laws = [
    { kind: "sine", amplitude: 8, frequencyHz: 2, phase: .3, shift: 1 },
    { kind: "ramp", intercept: 2, slope: -.5 },
    { kind: "sine", amplitude: .05, frequencyHz: 1.5, phase: 0, shift: 0 },
    { kind: "ramp", intercept: 0, slope: .4 },
];
const force = (law, t) => law.kind === "ramp" ? law.intercept + law.slope * t
    : law.amplitude * Math.sin(2 * Math.PI * law.frequencyHz * t + law.phase) + law.shift;

async function setup(scene) {
    const position = scene >= 2, moving = scene % 2 === 1;
    const world = await createSystem(module, [0, -10, 0]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 100 });
    world.setMaxPenetrationRecoverySpeed(.5);
    const axis = moving ? [1, 0, 0] : [0, 0, 1], anchor = [0, moving ? .125 : 0, 0];
    world.addBody({ fixed: !moving, mass: 6 });
    world.setInertia(0, [2, 3, 4]);
    world.addBody({ mass: 2 });
    world.setVelocity(1, axis.map(x => x * (position ? 0 : .75)));
    world.setInertia(1, [.25, .5, 1]);
    if (moving) for (const body of [0, 1]) world.setOrientation(body, [.5, .5, .5, .5]);
    assert.equal(world.addPrismatic(0, 1, anchor, axis), 0);
    const motor = position ? world.addLinearPositionMotor(0, 1, anchor, axis, laws[scene], .6)
        : world.addLinearMotorForce(0, 1, anchor, axis, laws[scene]);
    return { world, motor, position };
}

assert.equal(rows.length, 96);
for (let scene = 0; scene < 4; ++scene) {
    const { world, motor, position } = await setup(scene);
    for (let step = 1; step <= 24; ++step) {
        const row = rows[scene * 24 + step - 1];
        assert.equal(row.length, 31);
        assert.deepEqual(row.slice(0, 4), [scene, step, step * dt, 0]);
        if (step === 3 || step === 11) world.restore(world.checkpoint());
        world.step(dt);
        const guide = world.prismaticReaction(0);
        const values = [position ? world.driveReaction(motor).effort ?? world.driveReaction(motor)
            : force(laws[scene], step * dt)];
        for (const body of [0, 1]) {
            const { position: p, velocity, angularVelocity } = world.state(body);
            values.push(...p, ...velocity, ...angularVelocity);
        }
        values.push(...guide.force, ...guide.torque);
        values.forEach((value, i) => {
            const col = i + 4, tol = col === 4 || (col >= 22 && col < 28) ? 1e-10 : 1e-13;
            worst = Math.max(worst, Math.abs(value - row[col]));
            assert.ok(Math.abs(value - row[col]) <= tol,
                `scene=${scene} step=${step} field=${col}: ${value} vs ${row[col]}`);
        });
        assert.ok(Math.abs(world.prismaticTravel(0) - row[29]) <= 1e-13);
    }
}

{
    const { world } = await setup(0);
    const saved = world.checkpoint();
    assert.throws(() => world.addLinearMotorForce(0, 0, [0, 0, 0], [0, 0, 1], laws[0]), RangeError);
    assert.throws(() => world.addLinearMotorForce(0, 1, [0, 0, 0], [0, 0, 0], laws[0]), RangeError);
    assert.throws(() => world.addLinearMotorForce(0, 1, [0, 0, 0], [0, 0, 1], { kind: "ramp", intercept: NaN, slope: 1 }), RangeError);
    assert.throws(() => world.addLinearPositionMotor(0, 1, [0, 0, 0], [0, 0, 1], { kind: "sineStep", start: 0, end: 1, from: 0, to: 1 }), RangeError);
    assert.throws(() => world.addLinearPositionMotor(0, 1, [0, 0, 0], [0, 0, 1], laws[2], -1), RangeError);
    assert.throws(() => world.setLinearMotorForce(7, laws[0]), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}

if (process.env.REPORT_ERRORS) console.log("motor_linear wasm worst error", worst);
