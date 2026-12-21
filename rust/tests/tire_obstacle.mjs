// C++ ObsModTerrain and the full VW TMeasy model, via tire-full.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"), [0, 0, 0]);
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const rim = JSON.stringify({ Type: "Wheel", Template: "Wheel", Mass: 1, Inertia: [1, 1, 1] });
const full = await read("../../data/vehicle/VW_microbus/json/van_TMeasyTireFull.json");
const rows = (await read("tire-obstacle.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 216);
const methods = ["single", "four-points", "envelope"];
const scenes = [[160, .95, .1], [195, .145, .091], [175, .2, .038]];
const counts = [];
const peaks = [0, 0, 0, 0];
for (const [scene, params] of scenes.entries()) {
    for (const [kind, method] of methods.entries()) {
        world.reset();
        const d = world.addWheelObstacle([0, 0, -.0375], ...params, .6875);
        const id = world.addBody({ mass: 10, position: [0, 0, 1] });
        const wheel = world.addWheel(id, rim, full);
        world.setWheelDiscMethod(wheel, method);
        let hits = 0;
        for (let step = 0; step < 24; step++) {
            const row = rows[(3 * scene + kind) * 24 + step];
            assert.equal(row.length, 31);
            assert.deepEqual(row.slice(0, 3), [scene, kind, step]);
            const [endX, length, x, y, z, roll, yaw, vx, vy, vz, spin] = row.slice(3);
            assert.ok(Math.abs(d.endX - endX) < 1e-14);
            assert.ok(Math.abs(d.effectiveLength - length) < 1e-14);
            const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
            const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
            world.setReferenceToWorld(id, {position: [x, y, z], rotation: [cy * cr, cy * sr, sy * sr, sy * cr]});
            world.setVelocity(id, [vx, vy, vz]);
            const side = spin * Math.cos(roll);
            world.setAngularVelocity(id, [-side * Math.sin(yaw), side * Math.cos(yaw), spin * Math.sin(roll)]);
            const road = world.wheelTerrain(x, y);
            const k = world.tmeasyKinematics(wheel);
            assert.equal(k.inContact, row[19] < .376);
            if (k.inContact) hits++;
            const raw = world.tmeasyReportedSlip(wheel);
            assert.equal(k.longitudinalSlip, k.inContact ? raw : 0);
            const state = world.wheelState(wheel);
            const saved = world.checkpoint();
            world.restore(saved);
            assert.deepEqual(world.checkpoint(), saved);
            assert.deepEqual(world.wheelTerrain(x, y), road);
            assert.equal(world.tmeasyReportedSlip(wheel), raw);
            world.step(.002);
            const actual = [road.height, road.friction, ...road.normal, k.effectiveRadius, raw, k.internalSlip,
                state.depth, ...state.force, ...state.moment, ...world.tmeasyBristles(wheel)];
            actual.forEach((value, i) => {
                const error = Math.abs(value - row[14 + i]);
                const group = i < 5 ? 0 : i < 9 ? 1 : i < 15 ? 2 : 3;
                peaks[group] = Math.max(peaks[group], error);
                assert.ok(error < [1e-13, 1e-12, 1e-9, 1e-13][group],
                    `scene ${scene} method ${kind} step ${step} field ${i}: ${value} vs ${row[14 + i]}`);
            });
        }
        counts.push(hits);
    }
}
assert.deepEqual(counts, [14, 14, 15, 15, 15, 16, 9, 9, 11]);
console.log("ObsModTerrain peak errors (road, kinematics, wrench, bristles)", peaks);

world.resetWheelTerrain();
const saved = world.checkpoint();
for (const args of [[90, 1, .1], [270, 1, .1], [160, -1, .1], [160, 1, -.1], [160, 1, .1, -1], [NaN, 1, 0]]) {
    assert.throws(() => world.addWheelObstacle([0, 0, 0], ...args), RangeError);
    assert.deepEqual(world.checkpoint(), saved);
}
const d = world.addWheelObstacle([-2, 4, -.5], 135, 2, .25);
assert.equal(d.endX, 0);
assert.equal(world.wheelTerrain(-1, 6.5).friction, Math.fround(.8));
assert.ok(Math.abs(world.wheelTerrain(-1, 6.5).height + .375) < 1e-14);
assert.ok(world.wheelTerrain(-2.01, 4).normal[0] < -.6);
