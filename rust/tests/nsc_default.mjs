// Replays rust/tests/nsc-default.csv (src/tests/rust/nsc-default.sh) through Wasm with the same
// windows and tolerances as nsc_default.rs: ChSystemNSC with default materials and recovery.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope and no margin unless a case sets them.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    if (spec.box !== undefined) world.setMeshBoxMargin(id, 0);
    if (spec.cylinder !== undefined) world.setMeshCylinderMargin(id, 0);
    return id;
}

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("nsc-default.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 480);
const dt = 1 / 128;
const converged = { maxIterations: 20000, tolerance: 1e-14 };

async function scene(id, solver, psor) {
    const world = await createSystem(module, id === 2 ? [2, 0, -8] : [0, 0, -9.81]);
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    world.setJointSolver(solver);
    world.setChronoPsorSettings(psor);
    world.setNsc();
    addSharp(world, { fixed: true, box: [8, 8, 1], position: [0, 0, -0.5] });
    const sphere = (mass, inertia, position, velocity) => {
        const b = addSharp(world, { mass, radius: 0.5, inertia: [inertia, inertia, inertia], position });
        world.setVelocity(b, velocity);
    };
    if (id === 0) {
        for (const z of [0.5 - 1 / 64, 1.5 - 1 / 64 - 1 / 512, 2.5 - 1 / 64 - 1 / 512 - 1 / 2048])
            sphere(1, 0.1, [0, 0, z], [0, 0, 0]);
    } else if (id === 1) {
        sphere(2, 0.2, [0, 0, 0.5 - 1 / 1024], [2, 0, 0]);
    } else {
        sphere(1, 0.1, [0, 0, 0.5 + 1 / 256], [0.5, 0, -2]);
    }
    return world;
}

// Largest deviation over the first `steps` steps; q and -q are one rotation.
async function replay(mode, id, solver, psor, steps) {
    const world = await scene(id, solver, psor);
    const rows = table.filter(r => r[0] === mode && r[1] === id);
    const bodies = id === 0 ? 3 : 1;
    let worst = 0;
    for (let step = 0; step < steps; ++step) {
        world.step(dt);
        for (let i = 0; i < bodies; ++i) {
            const row = rows[step * bodies + i];
            assert.deepEqual(row.slice(2, 4), [step, i]);
            const { position, orientation, velocity, angularVelocity } = world.state(i + 1);
            const dot = orientation.reduce((sum, q, k) => sum + q * row[8 + k], 0);
            const q = dot < 0 ? orientation.map(x => -x) : orientation;
            [...position, ...q, ...velocity, ...angularVelocity].forEach((value, k) => {
                worst = Math.max(worst, Math.abs(value - row[5 + k]));
            });
        }
    }
    return worst;
}

// Windows end where single-precision Bullet parts from the exact geometry (see nsc_default.rs).
const [stack, slide, tilt] = [19, [15, 13], 1];
const closed = 1e-11;
for (const [id, steps] of [[0, stack], [1, slide[0]], [2, tilt]]) {
    const error = await replay(0, id, "chrono-psor", {}, steps);
    assert.ok(error < closed, `compiled defaults, scene ${id}: ${error}`);
}
for (const [id, steps] of [[0, stack], [1, slide[1]], [2, tilt]]) {
    const error = await replay(1, id, "chrono-psor", converged, steps);
    assert.ok(error < closed, `converged, scene ${id}: ${error}`);
}
// The tilt scene through step 26 at the 3.65e-7 of the single-precision normal (see nsc_default.rs).
for (const [mode, psor] of [[0, {}], [1, converged]]) {
    const error = await replay(mode, 2, "chrono-psor", psor, 27);
    assert.ok(error < 3.7e-7, `tilt, mode ${mode}: ${error}`);
}
// The disk solver stops after 50 sweeps against the converged C++ stack: 1.3e-9 measured (see nsc_default.rs).
const disk = await replay(1, 0, "psor", {}, stack);
assert.ok(disk < 1e-8, `default solver, stack: ${disk}`);

// The bounce of the tilt scene: 0.4f times the approach speed at the start of the step.
{
    const world = await scene(2, "chrono-psor", converged);
    world.step(dt);
    const approach = world.state(1).velocity[2];
    world.step(dt);
    const { velocity, angularVelocity } = world.state(1);
    assert.ok(Math.abs(velocity[2] + Math.fround(0.4) * approach) < 1e-12);
    assert.ok(Math.abs(velocity[0] - 0.5 * angularVelocity[1]) < 1e-9);
}

// The default minimum bounce speed of 0.15 m/s: an approach of 0.3 m/s rebounds at 0.4f * 0.3 m/s,
// below it, so the sphere leaves at the recovery speed of its 1/1024 m overlap, 0.125 m/s. PSOR runs to
// convergence: 50 sweeps stop 2.6e-11 short of that speed.
{
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("auto");
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings(converged);
    world.setNsc();
    addSharp(world, { fixed: true, box: [8, 8, 1], position: [0, 0, -0.5] });
    const b = addSharp(world, { mass: 1, radius: 0.5, inertia: [0.1, 0.1, 0.1], position: [0, 0, 0.5 - 1 / 1024] });
    world.setVelocity(b, [0, 0, -0.3]);
    world.step(dt);
    assert.ok(Math.abs(world.state(b).velocity[2] - 0.125) < 1e-12, `${world.state(b).velocity[2]}`);
}

// Defaults of setNsc are those of Nsc::default; invalid material leaves the world unchanged.
{
    const world = await scene(0, "psor", {});
    const before = world.checkpoint();
    for (const bad of [{ recovery: 1.5 }, { restitution: -0.1 }, { friction: NaN }, { maxRecoverySpeed: -1 }])
        assert.throws(() => world.setNsc(bad), RangeError);
    for (const key of ["friction", "restitution", "bounceThreshold", "recovery", "maxRecoverySpeed"])
        for (const value of [NaN, Infinity, -Infinity, -1e-300])
            assert.throws(() => world.setNsc({ [key]: value }), RangeError, `${key} ${value}`);
    assert.deepEqual(world.checkpoint(), before);
}
console.log("nsc default replay passed");
