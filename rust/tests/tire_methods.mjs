// Mounted tire sampling on the ramp, plateau and drop from tire-tmeasy.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rim = await read("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const tires = [
    await read("../../data/vehicle/generic/tire/FialaTire.json"),
    await read("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"),
];
const rows = (await read("tire-methods.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 150);
const methods = ["single", "four-points", "envelope"];
const counts = [[0, 0, 0], [0, 0, 0]];
for (const [model, tire] of tires.entries()) {
    for (const [kind, method] of methods.entries()) {
        world.reset();
        world.resetWheelTerrain(0, 0.75);
        world.addWheelHeightfield([0, 0, 0], 1, 2, 0.375, 3, [0, 0.125, 0.125, 0, 0.125, 0.125]);
        const id = world.addBody({ mass: 10, position: [0, 0, 1] });
        const wheel = world.addWheel(id, rim, tire);
        assert.equal(world.wheelDiscMethod(wheel), "single");
        world.setWheelDiscMethod(wheel, method);
        for (let step = 0; step < 25; step++) {
            const row = rows[(3 * model + kind) * 25 + step];
            assert.equal(row.length, 19);
            assert.deepEqual(row.slice(0, 3), [model, kind, step]);
            const [, , , x, z, angle, vx, vy, vz, spin] = row;
            world.setReferenceToWorld(id, { position: [x, 0, z],
                rotation: [Math.cos(angle / 2), Math.sin(angle / 2), 0, 0] });
            world.setVelocity(id, [vx, vy, vz]);
            world.setAngularVelocity(id, [0, spin * Math.cos(angle), spin * Math.sin(angle)]);
            const saved = world.checkpoint();
            const state = world.wheelState(wheel);
            if (state.depth > 0) counts[model][kind]++;
            world.step(0.001);
            const next = world.checkpoint();
            world.restore(saved);
            assert.equal(world.wheelDiscMethod(wheel), method);
            world.step(0.001);
            assert.deepEqual(world.checkpoint(), next);
            const b = model ? world.tmeasyBristles(wheel) : [0, 0];
            const actual = [state.depth, ...state.force, ...state.moment, ...b];
            actual.forEach((v, i) => assert.ok(Math.abs(v - row[10 + i]) < (i === 0 || i >= 7 ? 1e-13 : 1e-9),
                [model, kind, step, i, v, row[10 + i]].join(" ")));
        }
    }
}
assert.deepEqual(counts, [[12, 12, 16], [13, 13, 17]]);
const bare = world.addWheel(0, rim);
const saved = world.checkpoint();
for (const id of [bare, bare + 1]) {
    assert.throws(() => world.setWheelDiscMethod(id, "single"), RangeError);
    assert.throws(() => world.wheelDiscMethod(id), RangeError);
}
assert.throws(() => world.setWheelDiscMethod(0, "unknown"), RangeError);
assert.deepEqual(world.checkpoint(), saved);
