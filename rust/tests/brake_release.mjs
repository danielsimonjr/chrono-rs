// Four controlled rotor releases at both C++ sweep counts. The stable
// replay supplies physical angular velocities and never overrides signs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("brake-release.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const spec = JSON.stringify({ Type: "Brake", Template: "BrakeSimple", "Maximum Torque": 16 });
const spins = [[2, -3, 6, -5], [0, 0, 1e-9, -1e-9]];
const speedTol = 1e-12;

async function scene(sweeps) {
    const world = await createSystem(module, [0, 0, 0]);
    world.setJointSolver("chrono-bb");
    world.setBbContactSettings({ maxIterations: sweeps });
    const base = world.addBody({ fixed: true });
    const wheels = Array.from({ length: 4 }, () => {
        const rotor = world.addBody({ mass: 3 });
        world.setInertia(rotor, [3, 3, 2]);
        const hub = world.addLockRevolute(base, rotor, [0, 0, 0], [1, 0, 0, 0]);
        return { rotor, id: world.addSimpleBrake(hub, spec, true) };
    });
    return { world, wheels };
}

let row = 0, worst = 0;
for (const sweeps of [3000, 4096]) {
    for (const [variant, spin] of spins.entries()) {
        const { world, wheels } = await scene(sweeps);
        const steps = variant === 0 ? 5 : 3;
        for (let step = 0; step < steps; step++) {
            const locked = step === 0;
            for (const [i, { rotor, id }] of wheels.entries()) {
                const r = rows[row + i];
                assert.equal(r.length, 8);
                assert.deepEqual(r.slice(0, 5), [sweeps, variant, step, i, Number(locked)]);
                world.setBraking(id, locked ? 1 : 0.5);
                const state = world.brakeState(id);
                assert.equal(state.locked, locked);
                assert.equal(state.capacity, Math.abs(r[6]));
                if (step === 1) world.setAngularVelocity(rotor, [0, 0, spin[i]]);
                const before = world.state(rotor).angularVelocity[2];
                assert.ok(Math.abs(before - r[5]) < speedTol);
                if (!locked) assert.equal(r[6], before > 0 ? -8 : 8);
            }
            world.step(1e-3);
            for (const { rotor, id } of wheels) {
                const r = rows[row++];
                if (!locked) assert.ok(Math.abs(world.driveReaction(id) - r[6]) < 1e-12);
                const error = Math.abs(world.state(rotor).angularVelocity[2] - r[7]);
                worst = Math.max(worst, error);
                assert.ok(error < speedTol, `row ${row}: ${error}`);
            }
        }
    }
}
assert.equal(row, rows.length);
console.log(`controlled release, largest rotor speed error ${worst} rad/s`);

// The conditional replay can override a sign for one step only.
{
    const { world, wheels: [{ rotor, id }] } = await scene(3000);
    world.setAngularVelocity(rotor, [0, 0, 2]);
    world.setBraking(id, 0.5);
    world.setBrakeTie(id, -1);
    for (const torque of [8, -8]) {
        world.step(1e-3);
        assert.ok(Math.abs(world.driveReaction(id) - torque) < 1e-12);
    }
}
