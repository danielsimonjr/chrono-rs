// The steps of pitman_solvers.rs through WebAssembly: one 10 ms step of the HMMWV Pitman arm with
// setJointSolver("minres") against ChSolverSparseQR and ChSolverMINRES (rows 0 and 1 of pitman-solvers.csv) and with
// "chrono-psor" against ChSolverPSOR (row 4). Tolerances and their cause: pitman_solvers.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// Declared before the comparison.
const [POSITION, VELOCITY] = [2e-12, 2e-10];
const json = await readFile(new URL("../../data/vehicle/hmmwv/steering/HMMWV_PitmanArm.json", import.meta.url), "utf8");
const rows = (await readFile(new URL("pitman-solvers.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);

async function step(solver) {
    const world = await createSystem(module);
    world.setJointSolver(solver);
    const chassis = world.addBody({ mass: 2000, position: [0, 0, 0], fixed: true });
    const arm = world.addPitmanArm(chassis, json, [1.24498, 0, 0.101322], [0.9869963675381692, 0, 0.16074255959906542, 0]);
    world.setSteering(arm.actuator, 0.01);
    world.step(0.01);
    const s = world.steeringState(arm.actuator);
    // Rust measures the arm angle about the opposite axis of the Chrono motor.
    const out = [-s.displacement, -s.velocity];
    for (const id of [arm.link, arm.arm]) {
        const b = world.state(id);
        out.push(...b.position, ...b.velocity, ...b.angularVelocity);
    }
    return out;
}

for (const [solver, row] of [["minres", 0], ["minres", 1], ["chrono-minres", 1],
    ["gmres", 1], ["bicgstab", 1], ["chrono-psor", 4]]) {
    const got = await step(solver), reference = rows[row].slice(1);
    assert.equal(got.length, reference.length);
    let position = 0, velocity = 0;
    got.forEach((value, i) => {
        const error = Math.abs(value - reference[i]);
        if (i === 0 || (i >= 2 && (i - 2) % 9 < 3)) position = Math.max(position, error);
        else velocity = Math.max(velocity, error);
    });
    assert.ok(position <= POSITION && velocity <= VELOCITY, `${solver} row ${row}: ${position} ${velocity}`);
    console.log(`pitman-solvers row ${row} (${solver}): position ${position.toExponential(2)}, velocity ${velocity.toExponential(2)}`);
}
// "minres" selects the exact projection of "bb": the same state to the bit. The sweeps of "psor" end about 1e-10 away.
const [bb, minres, psor] = [await step("bb"), await step("minres"), await step("psor")];
assert.deepEqual(minres, bb);
assert.notDeepEqual(psor, bb);
for (const name of ["gmres", "bicgstab", "chrono-minres"]) {
    const sys = await createSystem(module, [0, 0, 0]);
    sys.setJointSolver(name);
    assert.equal(sys.jointSolver(), name);
    const a = sys.addBody({ mass: 2 }), b = sys.addBody({ mass: 3, position: [1, 0, 0] });
    sys.setVelocity(a, [2, 0, 0]);
    sys.setVelocity(b, [-1, 0, 0]);
    sys.addDistance(a, b, 1);
    sys.step(0.01);
    for (const id of [a, b]) assert.ok(Math.abs(sys.state(id).velocity[0] - 0.2) < 1e-12);
    sys.addDistance(a, b, 1, "max");
    const before = sys.checkpoint();
    assert.throws(() => sys.step(0.01), /Krylov joint solvers require bilateral rigid rows/);
    assert.deepEqual(sys.checkpoint(), before);
}
console.log("pitman_solvers.mjs: all checks passed");
