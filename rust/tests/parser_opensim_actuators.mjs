// Replays parser-opensim-actuators.csv through Wasm: point and torque actuators of ChParserOpenSim.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseOpenSim } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rows = (await read("parser-opensim-actuators.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const deck = await read("parser-opensim-actuators.osim");
// Case 2: the twist and spin reactions act on the other moving body.
const moving = deck
    .replace("<bodyB>ground</bodyB>\n        <torque_is_global>false", "<bodyB>weight</bodyB>\n        <torque_is_global>false")
    .replace("<bodyB>ground</bodyB>\n        <torque_is_global>true", "<bodyB>lever</bodyB>\n        <torque_is_global>true");
assert.notEqual(moving, deck);
// The difference grows from 2.8e-13 after the first step to 4.9e-11 at step 32:
// round-off of the load vectors carried through the 2048-sweep PSOR solves.
const TOLERANCE = 1e-10;
let worst = 0, samples = 0;
for (const trial of [0, 1, 2]) {
    const { actuators, ignoredCoordinateActuators, applyActuators, world } = await parseOpenSim(source, trial === 2 ? moving : deck);
    assert.deepEqual(actuators, ["push", "pull", "twist", "spin"]);
    assert.deepEqual(ignoredCoordinateActuators, []);
    world.setChronoPsorSettings({ maxIterations: 2048 });
    const steps = trial === 0 ? 32 : 16;
    for (let step = 0; step <= steps; step++) {
        if (step > 0) {
            const t = world.time;
            applyActuators(trial === 0 ? [0.5 + 20 * t, 0.75, -1 + 40 * t, 0] : [1, 1, 1, 1], { compiledQuirks: true });
            world.step(0.002);
        }
        for (let index = 0; index < 3; index++) {
            const row = rows.find(r => r[0] === trial && r[1] === step && r[2] === index);
            const s = world.state(index);
            const actual = [world.time, ...s.position, ...(s.rotation ?? s.orientation), ...s.velocity, ...s.angularVelocity];
            actual.forEach((v, k) => {
                worst = Math.max(worst, Math.abs(v - row[3 + k]));
                assert.ok(Math.abs(v - row[3 + k]) < TOLERANCE, `case ${trial} step ${step} body ${index} field ${k}: ${v} vs ${row[3 + k]}`);
            });
            samples++;
        }
    }
    assert.throws(() => applyActuators([1, 1, 1]));
    assert.throws(() => applyActuators([1, NaN, 1, 1]));
}
assert.equal(samples, rows.length);
console.log(`parser-opensim-actuators: ${samples} samples, largest error ${worst}`);
