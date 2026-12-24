// LinkLock scenes from utest_JOINT_revolute.cpp, mirrored in the native adapters.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("binding-pendulum.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const dt = 0.0005;
assert.equal(rows.length, 1002);
for (const scene of [0, 1]) {
    const world = await createSystem(source, [0, 0, -9.80665]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
    const pivot = scene ? [1, 2, 3] : [0, 0, 0];
    const half = scene ? -Math.PI / 8 : -Math.PI / 4;
    const q = [Math.cos(half), Math.sin(half), 0, 0];
    assert.throws(() => world.addBody({ inertia: [1, 0, 1] }), RangeError);
    assert.throws(() => world.addBody({ inertia: [1, Number.MIN_VALUE, 1] }), RangeError);
    const short = { length: 3, *[Symbol.iterator]() { yield 1; } };
    assert.throws(() => world.addBody({ inertia: short }), RangeError);
    assert.throws(() => world.addBody({ box: [1, 2, 3], inertia: [1, NaN, 1] }), RangeError);
    const ground = world.addBody({ fixed: true });
    assert.equal(ground, 0);
    const bob = world.addBody({ position: [pivot[0] + 2, pivot[1], pivot[2]], inertia: [0.04, 0.1, 0.1] });
    world.setOrientation(bob, q);
    world.addLockRevolute(bob, ground, pivot, q);
    const errors = [0, 0];
    for (let i = 0; i <= 500; ++i) {
        if (i) for (let j = 0; j < 20; ++j) world.step(dt);
        const r = rows[scene * 501 + i];
        assert.equal(r.length, 8);
        assert.equal(r[0], scene);
        assert.ok(Math.abs(r[1] - world.time) < 1e-12);
        const { position, velocity } = world.state(bob);
        for (let j = 0; j < 3; ++j) {
            errors[0] = Math.max(errors[0], Math.abs(position[j] - r[2 + j]));
            errors[1] = Math.max(errors[1], Math.abs(velocity[j] - r[5 + j]));
        }
    }
    assert.ok(errors.every(e => e < 1e-9), `scene ${scene} errors ${errors}`);
}
