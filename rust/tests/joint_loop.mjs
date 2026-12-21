// Moving three-body loop of two universal joints closed by an offset rod.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"), [0, 0, 0]);
world.setNsc();
world.setJointSolver("chrono-psor");
world.setChronoPsorSettings({ maxIterations: 50, tolerance: 0 });
const masses = [2, 1, 3];
for (const [i, position] of [[0,0,.375], [.625,-.125,.125], [1.25,.25,-.375]].entries()) {
    const id = world.addBody({ mass: masses[i], position });
    world.setInertia(id, [.5,.5,.5]);
    world.setVelocity(id, [.125,.25,-.0625]);
}
const joints = [0, 1].map(i => world.addUniversal(i, i+1, [i ? 1 : .25,.125,0], [1,0,0], [0,1,0]));
const rod = world.addDistanceAt(0, 2, [0,.25,.125], [1,.25,.5], Math.hypot(1, .375));
const csv = await readFile(new URL("./joint-loop.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.throws(() => world.distanceReactions(rod), RangeError);
let index = 0;
for (let step = 1; step <= 1024; step++) {
    const load = step <= 256 ? 8 : step <= 512 ? -8 : 0;
    world.applyForce(0, [0,0,load]);
    world.applyForce(2, [0,0,-load]);
    world.step(1 / 1024);
    if (step % 16 !== 0 && step % 256 !== 1) continue;
    const energy = masses.reduce((sum, mass, i) => {
        const state = world.state(i);
        return sum + .5 * mass * Math.hypot(...state.velocity)**2 + .25 * Math.hypot(...state.angularVelocity)**2;
    }, 0);
    const a = world.pointToWorld(0, [0,.25,-.25]);
    const c = world.pointToWorld(2, [-.25,0,.875]);
    const distance = Math.hypot(...a.map((v, i) => v - c[i]));
    const values = [step, world.time, energy, distance, world.distanceReaction(rod)];
    for (const id of joints) {
        for (const r of world.universalReactions(id)) values.push(...r.anchor, ...r.force, ...r.torque);
    }
    for (const r of world.distanceReactions(rod)) values.push(...r.anchor, ...r.force, ...r.torque);
    const expected = rows[index++];
    assert.equal(values.length, expected.length);
    values.forEach((x, i) => {
        const tolerance = i < 2 ? 0 : i < 4 || (i >= 5 && (i - 5) % 9 < 3) ? 1e-10 : 1e-8;
        assert.ok(Math.abs(x - expected[i]) <= tolerance, `step ${step} field ${i} ${x} vs ${expected[i]}`);
    });
}
assert.equal(index, rows.length);
