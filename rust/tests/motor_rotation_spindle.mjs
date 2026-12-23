// ChLinkMotorRotationSpeed with each spindle constraint through Wasm: the table of motor_rotation_spindle.rs at the
// same tolerances, 1e-11 relative to the larger of one and the expected value, and 1e-10 for the motor torque.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-11, TORQUE_TOLERANCE = 1e-10;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-rotation-spindle.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 480);
const half = 0.2, s = Math.sin(half) / Math.SQRT2;
const frame = { position: [0.2, 0, 0], rotation: [Math.cos(half), s, s, 0] };
let worst = [0, 0];
for (const [scene, spindle] of ["revolute", "free", "cylindrical", "oldham"].entries()) {
    const world = await createSystem(module, [0, -9.81, -3]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    const rotor = world.addBody({ mass: 2, position: [0.3, 0.1, -0.2] });
    world.setInertia(rotor, [0.1, 0.2, 0.3]);
    const stator = world.addBody({ mass: 1, fixed: true });
    assert.throws(() => world.addRotationSpeedMotor(rotor, stator, frame, { spindle: "prismatic" }), RangeError);
    assert.throws(() => world.addRotationSpeedMotor(rotor, rotor, frame, { spindle }), RangeError);
    const motor = world.addRotationSpeedMotor(rotor, stator, frame, { speed: 2, spindle });
    assert.equal(motor, 0);
    world.setAngularVelocity(rotor, [0.5, -1, 0.3]);
    world.setVelocity(rotor, [0.2, 0, 0.1]);
    for (const v of rows.filter(r => r[0] === scene)) {
        world.step(1e-3);
        const st = world.state(rotor);
        const q = st.orientation[0] * v[6] < 0 ? st.orientation.map(c => -c) : st.orientation;
        const actual = [world.time, ...st.position, ...q, ...st.velocity, ...st.angularVelocity,
            world.rotationSpeedRate(motor), world.rotationSpeedTorque(motor).torque];
        actual.forEach((a, i) => {
            const kind = i + 1 === actual.length ? 1 : 0;
            const e = v[2 + i], error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst[kind] = Math.max(worst[kind], error);
            assert.ok(error < [TOLERANCE, TORQUE_TOLERANCE][kind], `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${e}`);
        });
    }
}
console.log(`motor-rotation-spindle: ${rows.length} samples, largest error ${worst[0]} (torque ${worst[1]})`);
