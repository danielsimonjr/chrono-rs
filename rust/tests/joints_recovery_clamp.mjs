// The default recovery clamp of the joint rows through Wasm: the table of joints_recovery_clamp.rs at the same
// tolerance, 1e-12 m and 1e-12 m/s absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const TOLERANCE = 1e-12;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("joints-recovery-clamp.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 24);

async function world(scene, recovery = null) {
    const w = await createSystem(module, [0, 0, 0]);
    w.setNsc();
    w.setJointSolver("chrono-psor");
    w.setChronoPsorSettings({ maxIterations: 2000, tolerance: 0 });
    w.setMaxPenetrationRecoverySpeed(recovery);
    const kind = scene % 4, start = kind === 1 ? [0.5, 0, 0] : [0, 0, 0];
    const body = w.addBody({ mass: 2, position: start });
    w.setInertia(body, [0.1, 0.2, 0.3]);
    const ground = w.addBody({ mass: 1, fixed: true });
    if (kind === 0) w.addUniversal(body, ground, [0, 0, 0], [1, 0, 0], [0, 1, 0]);
    else if (kind === 1) w.addRevoluteSpherical(ground, body, [0, 0, 0], [0, 0, 1], start);
    else if (kind === 2) w.addPrismatic(body, ground, [0, 0, 0], [0, 1, 0]);
    else w.addLockRevolute(body, ground, [0, 0, 0], [1, 0, 0, 0]);
    const offset = scene < 4 ? [0.01, 0, 0] : [-3e-4, 0, 2e-4];
    w.setPosition(body, start.map((s, i) => s + offset[i]));
    return { w, body };
}

let worst = 0;
for (let scene = 0; scene < 8; scene++) {
    const { w, body } = await world(scene);
    for (const v of rows.filter(r => r[0] === scene)) {
        w.step(1e-3);
        const st = w.state(body);
        const actual = [w.time, ...st.position, ...st.velocity, ...st.angularVelocity];
        actual.forEach((a, i) => {
            const error = Math.abs(a - v[2 + i]);
            worst = Math.max(worst, error);
            assert.ok(error < TOLERANCE, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${v[2 + i]}`);
        });
    }
}
// An explicit recovery speed replaces the default: 0.2 m/s moves the body by 0.2 mm in a step.
for (let kind = 0; kind < 4; kind++) {
    const { w, body } = await world(kind, 0.2);
    const x = w.state(body).position[0];
    w.step(1e-3);
    assert.ok(Math.abs(x - w.state(body).position[0] - 2e-4) < 1e-15, `kind ${kind}`);
}
console.log(`joints-recovery-clamp: 24 steps, largest error ${worst}`);
