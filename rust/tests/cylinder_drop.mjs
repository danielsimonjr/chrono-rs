// Replay the C++ drop of a tilted cylinder onto a box floor through Wasm: same file and checks as cylinder_drop.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./cylinder-drop.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const RADIUS = 0.467, HEIGHT = 0.254, MASS = 66.4;
const TILTS = [0.02, 0.1, 0.3];
const axisZ = q => 2 * (q[0] * q[0] + q[3] * q[3]) - 1;
const times = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const aboutX = angle => [Math.cos(angle / 2), Math.sin(angle / 2), 0, 0];

// The scalar mode follows the C++ drop to 3.7e-14 until step 1000. The analytic contacts of the default mode follow the
// position to 2.5e-2 m until step 500. Both modes give the C++ outcome at step 1500.
const drops = ["scalar", "auto"].flatMap(mode => TILTS.map((tilt, kase) => [mode, kase, tilt]));
for (const [mode, kase, tilt] of drops) {
    const [until, tolerance] = mode === "scalar" ? [1000, 3.7e-14] : [500, 2.5e-2];
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode(mode);
    world.setJointSolver("chrono-psor");
    // The scalar (Bullet) drops take the compiled material and the rotation of step 0 of the table, as cylinder_drop.rs.
    world.setNsc(mode === "scalar"
        ? { friction: Math.fround(0.6), restitution: Math.fround(0.4), bounceThreshold: 0, recovery: 1 }
        : { friction: 0.6, restitution: 0, bounceThreshold: 0.15 });
    world.addBody({ fixed: true, mass: 1, position: [0, 0, -0.5], box: [20, 20, 1] });
    const transverse = MASS * (3 * RADIUS * RADIUS + HEIGHT * HEIGHT) / 12;
    world.addBody({ mass: MASS, cylinder: [RADIUS, HEIGHT], inertia: [transverse, MASS * RADIUS * RADIUS / 2, transverse],
        position: [0, 0, RADIUS + 0.5 * HEIGHT * Math.sin(tilt) + 0.01] });
    world.setReferenceToWorld(1, { position: mode === "scalar" ? rows.find(r => r[0] === kase).slice(2, 5) : [0, 0, RADIUS + 0.5 * HEIGHT * Math.sin(tilt) + 0.01],
        rotation: mode === "scalar" ? rows.find(r => r[0] === kase).slice(5, 9) : times(aboutX(tilt), aboutX(Math.PI / 2)) });
    world.setCollisionEnvelope(0, 0.03);
    world.setCollisionEnvelope(1, 0.03);
    world.setMeshBoxMargin(0, 0.01);
    world.setMeshCylinderMargin(1, 0.01);
    let step = 0;
    for (const row of rows.filter(r => r[0] === kase && r[1] <= 1500)) {
        while (step < row[1]) { world.step(1e-3); step++; }
        const state = world.state(1);
        const q = state.rotation ?? state.orientation;
        if (row[1] <= until) {
            const dp = Math.hypot(...state.position.map((x, i) => x - row[2 + i]));
            const dq = Math.max(...q.map((x, i) => Math.abs(x - row[5 + i])));
            assert.ok(dp < tolerance, `${mode} case ${kase} step ${row[1]}: ${dp}`);
            assert.ok(mode === "auto" || dq < tolerance, `case ${kase} step ${row[1]}: ${dq}`);
        }
        if (row[1] === 1500) {
            for (const z of [Math.abs(axisZ(q)), Math.abs(axisZ(row.slice(5, 9)))]) {
                assert.equal(z > 0.99, kase === 2, `case ${kase}: ${z}`);
                assert.ok(kase === 2 || z < 0.1, `case ${kase}: ${z}`);
            }
        }
    }
}
