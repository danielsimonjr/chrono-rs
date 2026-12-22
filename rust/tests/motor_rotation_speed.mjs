// ChLinkMotorRotationSpeed through Wasm: the table of motor_rotation_speed.rs at the same tolerance, 1e-11 relative to
// the larger of one and the expected value.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-rotation-speed.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 120);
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
    assert.throws(() => world.addRotationSpeedMotor(rotor, rotor, frame), RangeError);
    assert.throws(() => world.addRotationSpeedMotor(rotor, stator, frame, { offset: Infinity }), RangeError);
    assert.throws(() => world.addRotationSpeedMotor(rotor, stator, frame, { extra: 1 }), RangeError);
    const motor = world.addRotationSpeedMotor(rotor, stator, frame, { speed: 2, offset });
    assert.equal(motor, 0);
    assert.throws(() => world.setRotationSpeed(motor, NaN), RangeError);
    for (const v of rows.filter(r => r[0] === scene)) {
        world.setRotationSpeed(motor, speed(v[1]));
        world.step(5e-3);
        const actual = [world.time, world.rotationSpeedRate(motor)];
        for (const [b, at] of [[rotor, 4], [stator, 17]]) {
            const s = world.state(b);
            const q = s.orientation.reduce((d, c, i) => d + c * v[at + 3 + i], 0) < 0
                ? s.orientation.map(c => -c) : s.orientation;
            actual.push(...s.position, ...q, ...s.velocity, ...s.angularVelocity);
        }
        actual.forEach((a, i) => {
            const e = v[2 + i], error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst = Math.max(worst, error);
            assert.ok(error < 1e-11, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${e}`);
        });
    }
}
console.log(`motor-rotation-speed: ${rows.length} samples, largest error ${worst}`);
