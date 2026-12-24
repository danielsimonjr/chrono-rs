// A failed step throws a RangeError that names its cause, and keeps the state.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const DT = 0.01;

// Two rods of different length between the same points: no velocity satisfies both rows.
function contradiction(world, radius) {
    const [a, b] = [0, 0.9].map(x => world.addBody({ mass: 1, position: [x, 0, 0], radius }));
    for (const length of [0.5, 2]) world.addDistance(a, b, length);
}
function fails(world, step, cause) {
    const before = world.checkpoint();
    assert.throws(step, error => error instanceof RangeError && error.message === `Failed simulation step: ${cause}`);
    assert.deepEqual(world.checkpoint(), before);
}

{
    const world = await createSystem(module);
    world.setJointSolver("psor");
    contradiction(world, 0);
    fails(world, () => world.step(DT), "no velocity satisfies all joint rows");
    // An invalid argument has no cause and keeps the general message.
    assert.throws(() => world.step(-DT), /^RangeError: Invalid Chrono input or failed simulation step$/);
    assert.throws(() => world.step(NaN), /^RangeError: Invalid Chrono input or failed simulation step$/);
    world.reset();
    world.addBody();
    world.step(DT);
}
{
    const world = await createSystem(module);
    world.setJointSolver("psor");
    contradiction(world, 0.5);
    world.setNsc({ friction: 0.5 });
    const cause = "the contact solver did not converge";
    fails(world, () => world.step(DT), cause);
    fails(world, () => world.stepFiltered(DT), cause);
}
{
    const system = await createShaftCoupledSystem(module);
    system.world.setJointSolver("psor");
    contradiction(system.world, 0);
    fails(system, () => system.step(DT), "no velocity satisfies all joint rows");
}
console.log("Step failures: 4 named causes, state unchanged");
