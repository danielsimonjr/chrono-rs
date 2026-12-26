// ChLinkLockRevolute through Wasm: the replay of joint_lock_multipliers.rs on the same compiled rows
// (joint-lock-multipliers.csv), with linkMultipliers and linkReactions. Tolerance as joint_lock_multipliers.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joint-lock-multipliers.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 300);
const TOL = 1e-9;
const turn = (axis, a) => [Math.cos(a / 2), ...axis.map(x => x * Math.sin(a / 2))];
let worst = 0;
for (let scene = 0; scene < 3; scene++) {
    const world = await createSystem(module, [0.5, 0.3, -9.81]);
    world.setNsc();
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    world.setMaxPenetrationRecoverySpeed(0.6);
    const truss = world.addBody({ mass: 1, fixed: true });
    const b1 = world.addBody({ mass: 1.5, position: [0.4, 0.1, 0.1] });
    world.setInertia(b1, [0.02, 0.03, 0.04]);
    world.setOrientation(b1, turn([0, 1, 0], 0.5));
    world.addLockRevolute(b1, truss, [0.1, 0, 0.2], turn([0.6, 0.8, 0], 0.7));
    if (scene > 0) {
        const b2 = world.addBody({ mass: 3, position: [0.9, 0.2, 0] });
        world.setInertia(b2, [0.2, 0.25, 0.3]);
        world.setOrientation(b2, turn([1, 0, 0], 0.3));
        world.addLockRevolute(b2, b1, [0.7, 0.1, 0.2], turn([0.8, 0, 0.6], -1.1));
        if (scene === 2) world.setPosition(b2, [0.9003, 0.1996, 0]);
    }
    assert.throws(() => world.linkMultipliers(0), RangeError);
    for (const [, step, hinge, ...want] of rows.filter(r => r[0] === scene)) {
        if (hinge === 0) world.step(1e-3);
        const multipliers = world.linkMultipliers(hinge);
        assert.equal(multipliers.length, 5);
        const got = [...multipliers, ...world.linkReactions(hinge).flatMap(l => [...l.force, ...l.torque])];
        assert.equal(got.length, want.length);
        got.forEach((g, i) => {
            const error = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
            worst = Math.max(worst, error);
            assert.ok(error < TOL, `scene ${scene} step ${step} hinge ${hinge} column ${i}: ${g} against ${want[i]}`);
        });
    }
}
console.log(`lock multipliers: ${rows.length} rows, largest error ${worst.toExponential(2)}`);
