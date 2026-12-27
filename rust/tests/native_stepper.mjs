// The collision callback of binding-callback.sh through Wasm against binding-callback.csv, as native_stepper.rs.
// The timesteppers of a system in JS are in core_system_implicit.mjs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("binding-callback.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 61);
const world = await createSystem(wasm, [0, 0, -9.81]);
world.setNsc();
world.setJointSolver("chrono-psor");
world.setChronoPsorSettings({ maxIterations: 300, tolerance: 5e-8 });
world.addBody({ mass: 1, fixed: true });
const ball = world.addBody({ mass: 2, position: [0.1, -0.2, 0.6], inertia: [0.05, 0.05, 0.05] });
world.setVelocity(ball, [1, 0.3, 0]);
world.setAngularVelocity(ball, [1, -2, 3]);
let calls = 0, worst = 0;
const handle = world.registerCustomCollisionCallback(system => {
    calls++;
    const [x, y, z] = system.state(1).position, depth = z - 0.25;
    return depth < 0.03 ? [{ a: 0, b: 1, depth, normal: [0, 0, 1], pointA: [x, y, 0], pointB: [x, y, depth], effectiveRadius: 0.1 }] : [];
});
rows.forEach((expected, i) => {
    for (let k = 0; k < (i ? 5 : 0); k++) world.step(0.002);
    const s = world.state(1);
    [world.time, ...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity].forEach((v, k) => {
        worst = Math.max(worst, Math.abs(v - expected[k]));
    });
    assert.equal(world.contactReports().length, expected[14]);
});
assert.equal(calls, 300);
assert.ok(worst < 1e-11, `${worst}`);
world.unregisterCustomCollisionCallback(handle);
world.step(0.002);
assert.equal(calls, 300);
console.log(`callback contacts: ${worst.toExponential(1)}`);
