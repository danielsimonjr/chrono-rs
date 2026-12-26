// The articulated chassis connector through Wasm (addRearChassis) against the compiled ChassisConnectorArticulated: the
// replay of an_articulated_connector_follows_the_compiled_one in rust/tests/connectors.rs with the same table
// (connector-articulated.csv, whose format stands in src/tests/rust/connector-articulated.sh) and the same bounds.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const text = file => readFile(new URL(file, import.meta.url), "utf8");
const [FRONT, REAR, CONNECTOR] = await Promise.all(["FrontChassis", "RearChassis", "Connector"]
    .map(name => text(`../../data/vehicle/articulated_chassis/ACV_${name}.json`)));
const [[limit], ...rows] = (await text("connector-articulated.csv")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 44);
// Angle (rad), position (m), quaternion, velocity (m/s) and angular velocity (rad/s); measured, native
// and Wasm: [8.9e-12, 9.2e-12, 3.6e-12, 9.0e-9, 1.0e-8].
const BOUNDS = [5e-11, 5e-11, 2e-11, 5e-8, 5e-8];
const worst = BOUNDS.map(() => 0);
const turn = (angle, axis) => [Math.cos(angle / 2), ...[0, 1, 2].map(k => k === axis ? Math.sin(angle / 2) : 0)];
const product = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const rotation = product(turn(0.73, 2), turn(-0.28, 1));
const rotate = v => product(product(rotation, [0, ...v]), rotation.map((x, k) => k ? -x : x)).slice(1);
const gap = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));

// The steering input that the reference gives before a step.
const input = step => step > 0 ? 0.9 * Math.sin(4 * 1e-3 * (step - 1)) ** 3 : 0;

// By default a step turns the rear chassis by the input that it has. The residual of the compiled motor holds the angle of the
// last Update (ChLinkMotorRotationAngle::Update), so that a step without contacts turns it by the input of the step before:
// setStaleResidual does the same, and without it the port gets every input one step late.
for (const [variant, lag] of [[0, false], [1, false], [0, true], [1, true]]) {
    const given = step => input(lag ? step : step - 1);
    const world = await createSystem(wasm, [0, 0, -9.81]);
    world.setJointSolver("bb");
    world.setBbContactSettings({ maxIterations: 1000 });
    const front = world.addChassis(FRONT, { position: [3, 4, -1], rotation, speed: variant ? 5 : 0, fixed: !variant });
    const { chassis: rear, actuator } = world.addRearChassis(front, REAR, CONNECTOR);
    world.setStaleResidual(actuator, lag);
    // The compiled rear chassis starts at rest (ChChassis.cpp:294-330).
    world.setVelocity(rear.body, [0, 0, 0]);
    world.setAngularVelocity(rear.body, [0, 0, 0]);
    if (variant) world.setAngularVelocity(front.body, rotate([0.2, -0.3, 0.5]));
    for (let step = 0; step <= 1000; step++) {
        if (step) {
            world.setSteering(actuator, given(step));
            world.step(1e-3);
        }
        const row = rows.find(r => r[0] === variant && r[1] === step);
        if (!row) continue;
        const { displacement, target } = world.steeringState(actuator);
        assert.ok(Math.abs(input(step) - row[2]) < 1e-15);
        // GetMaxSteeringAngle times the input, turned the other way.
        assert.ok(Math.abs(target + limit * given(step)) < 1e-15);
        const errors = [Math.abs(displacement - row[3]), 0, 0, 0, 0];
        for (const [i, { body }] of [front, rear].entries()) {
            const r = row.slice(4 + 13 * i, 17 + 13 * i), s = world.state(body);
            for (const [k, e] of [gap(s.position, r.slice(0, 3)),
                Math.max(...s.orientation.map((x, k) => Math.abs(x - r[3 + k]))), gap(s.velocity, r.slice(7, 10)),
                gap(s.angularVelocity, r.slice(10, 13))].entries()) errors[k + 1] = Math.max(errors[k + 1], e);
        }
        for (const [k, e] of errors.entries()) {
            worst[k] = Math.max(worst[k], e);
            assert.ok(e <= BOUNDS[k], `variant ${variant} step ${step} value ${k}: ${e}`);
        }
    }
    for (const value of [1.1, NaN]) assert.throws(() => world.setSteering(actuator, value), RangeError);
    for (const bad of ["0", "-30", "180", "1e999", '"30"'])
        assert.throws(() => world.addRearChassis(front, REAR, CONNECTOR.replace("30", bad)), RangeError);
}
console.log(`connectors: largest errors ${worst.map(x => x.toExponential(1)).join(" ")}`);
