// GetMotorTorque and GetReaction2 of ChLinkMotorRotationSpeed through Wasm: the table of motor_rotation_torque.rs at
// the same tolerance, 2e-9 relative to the larger of one and the expected value.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-rotation-torque.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 120);
const TOLERANCE = 2e-9;
const frame = { position: [0.5, 0, 0], rotation: [Math.cos(0.35), Math.sin(0.35), 0, 0] };
const speed = step => step <= 20 ? 2 : step <= 30 ? 0 : -1.5;
let worst = 0;
for (const [scene, [free, offset]] of [[false, 0.3], [true, -0.2]].entries()) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    const stator = world.addBody({ mass: 3, fixed: !free });
    const rotor = world.addBody({ mass: 2, position: [0.5, 0, 0] });
    world.setInertia(stator, [0.6, 0.5, 0.4]);
    world.setInertia(rotor, [0.3, 0.4, 0.5]);
    if (free) for (const b of [stator, rotor]) world.setAngularVelocity(b, [0.2, -0.1, 0.3]);
    const motor = world.addRotationSpeedMotor(rotor, stator, frame, { speed: 2, offset });
    assert.equal(motor, 0);
    assert.throws(() => world.rotationSpeedTorque(motor), RangeError);
    assert.throws(() => world.rotationSpeedTorque(motor + 1), RangeError);
    for (const v of rows.filter(r => r[0] === scene)) {
        world.setRotationSpeed(motor, speed(v[1]));
        world.step(5e-3);
        const { torque, force, reactionTorque } = world.rotationSpeedTorque(motor);
        [torque, ...force, ...reactionTorque].forEach((a, i) => {
            const e = v[2 + i];
            worst = Math.max(worst, Math.abs(a - e) / Math.max(1, Math.abs(e)));
            assert.ok(Math.abs(a - e) < TOLERANCE * Math.max(1, Math.abs(e)), `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${e}`);
        });
    }
}
console.log(`motor-rotation-torque: ${rows.length} samples, largest error ${worst}`);
