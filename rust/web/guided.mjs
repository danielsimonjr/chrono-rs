// Compare the lateral motion of three rear axles under one-sided loading.
// The test stands have fixed chassis, zero gravity and bare spindles.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { basename, join } from "node:path";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const sim = await createShaftCoupledSystem(bytes);
const { world } = sim;
world.setJointSolver("bb");
async function stand(y, path) {
    const file = process.argv[4] ? join(process.argv[4], path) : new URL(basename(path), import.meta.url);
    const json = await readFile(file, "utf8");
    const chassis = world.addBody({ fixed: true, position: [0, y, 0] });
    const axle = sim.addGuidedAxle(chassis, json);
    assert.equal(axle.steering, null);
    return { y, axle };
}

const rigs = [
    await stand(0, "uaz/suspension/UAZBUS_RearPushPipeAxle.json"),
    await stand(3, "gclass/suspension/G500_RearAxle.json"),
    await stand(6, "duro/suspension/duro_dedion_axle.json"),
];
function advance(scene, load) {
    for (const { axle } of rigs) scene.world.applyForce(axle.spindles[0], [0, 0, load]);
    scene.step(0.0001);
}
function sample({ axle, y }) {
    const [left, right] = axle.spindles.map(id => world.state(id).position);
    const span = Math.hypot(...left.map((value, i) => value - right[i]));
    assert.ok(Math.abs(span - axle.track) < 1e-6);
    const shift = world.state(axle.tube).position[1] - y;
    const shock = world.springState(axle.shocks[0]);
    assert.ok(shock.force * shock.velocity <= 0);
    return [1000 * (left[2] - right[2]), 1000 * shift, world.springState(axle.springs[0]).force, shock.force];
}

const columns = ["delta_z_mm", "tube_shift_y_mm", "spring_N", "damper_N"];
console.log(["time_s", "left_load_N", ...["uaz", "g500", "duro"].flatMap(name =>
    columns.map(col => name + "_" + col))].join(","));
let replay;
for (let i = 0; i <= 160; i++) {
    const load = i > 32 && i <= 128 ? 9000 : 0;
    if (i) advance(sim, load);
    if (replay) advance(replay, load);
    if (i === 64) {
        const saved = sim.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createShaftCoupledSystem(bytes);
        replay.restore(saved);
    }
    if (i % 4 !== 0) continue;
    const values = rigs.map(sample);
    if (i === 0) {
        for (const [, , force] of values) assert.ok(Math.abs(force - 6376.5) < 1e-6);
    }
    if (i === 128) {
        // The Panhard rods start horizontal. The Duro's off-center Watt
        // pivot produces a larger lateral displacement during roll.
        const [uaz, g500, duro] = values;
        for (const [height] of values) assert.ok(height > 1);
        assert.ok(Math.abs(uaz[1]) < 0.01 && Math.abs(g500[1]) < 0.01 && duro[1] > 1);
    }
    if (replay) assert.deepEqual(replay.checkpoint(), sim.checkpoint());
    console.log([world.time, load, ...values.flat()].map(v => v.toFixed(10)).join(","));
}
