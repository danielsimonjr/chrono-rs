// ChLinkLockScrew nuts driven along fixed threads by gravity.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-screw.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005;
// Declared before the comparison, as in joint_screw.rs. Scene 3 starts off
// the thread, where ChLinkLockScrew splits the correcting impulse
// differently from the exact gradient.
const tolerance = (scene, i) => i <= 1 ? 0 : i === 2 ? 1e-15 : scene === 3 ? 1e-6
    : i <= 9 ? 3e-12 : 2e-11;
const half = Math.PI / 12;
const scenes = [
    { rotation: [1, 0, 0, 0], point: [0, 0, 0], lead: 0.4, spin: 0 },
    { rotation: [1, 0, 0, 0], point: [0.5, -1, 2], lead: -0.4, spin: -3 },
    { rotation: [Math.cos(half), Math.sin(half), 0, 0], point: [1, 2, 3], lead: 0.25, spin: 20 },
    // Twisted 2 mrad about the axis after the joint is created.
    { rotation: [Math.cos(Math.PI / 8), 0, Math.sin(Math.PI / 8), 0], point: [-1, 0.5, 0],
        lead: 0.3, spin: 2, twist: 2e-3 },
];
// Hamilton product a * b of [w, x, y, z] quaternions.
const multiply = ([aw, ax, ay, az], [bw, bx, by, bz]) => [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
];
let row = 0, largest = 0;
for (const [scene, { rotation, point, lead, spin, twist = 0 }] of scenes.entries()) {
    const world = await createSystem(module, [0, 0, -9.80665]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const ground = world.addBody({ fixed: true });
    const nut = world.addBody({ mass: 2, position: point });
    world.setOrientation(nut, rotation);
    world.setInertia(nut, [0.1, 0.1, 0.04]);
    const axis = world.directionToWorld(nut, [0, 0, 1]);
    world.setAngularVelocity(nut, axis.map(v => spin * v));
    world.setVelocity(nut, axis.map(v => lead / (2 * Math.PI) * spin * v));
    for (const bad of [0, NaN, Infinity]) {
        assert.throws(() => world.addScrew(ground, nut, point, axis, bad), RangeError);
    }
    assert.throws(() => world.addScrew(ground, nut, point, [0, 0, 0], lead), RangeError);
    world.addScrew(ground, nut, point, axis, lead);
    if (twist !== 0) {
        const s = Math.sin(twist / 2);
        world.setOrientation(nut, multiply([Math.cos(twist / 2), ...axis.map(v => s * v)], rotation));
    }
    for (let step = 1; step <= 1000; step++) {
        world.step(dt);
        if (step !== 1 && step % 20 !== 0) continue;
        const { position, orientation, velocity, angularVelocity } = world.state(nut);
        const values = [scene, step, world.time, ...position, ...orientation, ...velocity,
            ...angularVelocity];
        const expected = rows[row++];
        assert.equal(values.length, expected.length);
        values.forEach((value, i) => {
            if (scene < 3) largest = Math.max(largest, Math.abs(value - expected[i]));
            assert.ok(Math.abs(value - expected[i]) <= tolerance(scene, i),
                `scene ${scene}, step ${step}, field ${i}: ${value} vs ${expected[i]}`);
        });
    }
}
assert.equal(row, rows.length);
console.log(`joint-screw: ${row} rows, largest error in scenes 0 to 2 ${largest.toExponential(2)}`);
