// Mount Pac89, Pac02 and TMsimple tires through Wasm: parameter files, bristles,
// kinematics, rejection of invalid input and checkpoint restore.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const data = "../../data/vehicle/";
const rim = await read(data + "hmmwv/wheel/HMMWV_Wheel.json");
const pac89 = await read(data + "hmmwv/tire/HMMWV_Pac89Tire.json");
const tms = await read(data + "hmmwv/tire/HMMWV_TMsimpleTire.json");
const pac02 = await read(data + "hmmwv/tire/HMMWV_Pac02Tire.json");
const tir = await read(data + "hmmwv/tire/HMMWV_Pac02Tire.tir");
const van02 = await read(data + "VW_microbus/json/van_Pac02Tire.json");

const cases = [
    { name: "Pac89", json: pac89, radius: 0.464 },
    { name: "TMsimple", json: tms, radius: 0.4699 },
    { name: "Pac02", json: pac02, options: { tir }, radius: null },
    { name: "Pac02 explicit", json: van02, radius: 0.376 },
];
for (const { name, json, options, radius } of cases) {
    const world = await createSystem(module, [0, 0, -9.81]);
    const id = world.addBody({ mass: 10, position: [0, 0, 1] });
    const initial = world.checkpoint();
    assert.throws(() => world.addHandlingWheel(id, rim, json.replace("Template", "Templat")), RangeError, name);
    assert.throws(() => world.addHandlingWheel(id, rim, json, { side: "up", ...options }), RangeError, name);
    assert.deepEqual(world.checkpoint(), initial, name);
    const wheel = world.addHandlingWheel(id, rim, json, options);
    const mounted = world.checkpoint();
    assert.throws(() => world.fitHandling(wheel, json, options), RangeError, name);
    assert.deepEqual(world.checkpoint(), mounted, name);
    const r = radius ?? world.handlingKinematics(wheel).effectiveRadius;
    // In flight: no bristles, the free radius and no load.
    assert.equal(world.handlingKinematics(wheel).inContact, false, name);
    assert.deepEqual(world.handlingBristles(wheel), [0, 0], name);
    world.setVelocity(id, [4, 0.3, -0.05]);
    world.setAngularVelocity(id, [0, 4 / r, 0]);
    // Translate the infinite road to impose the same relative height.
    world.setWheelRoad(wheel, [0, 0, world.state(id).position[2] - (r - 0.03)], [0, 0, 1], 0.8);
    const k = world.handlingKinematics(wheel);
    assert.ok(k.inContact && k.loaded && Math.abs(k.depth - 0.03) < 1e-3, name);
    const s = world.wheelState(wheel);
    assert.ok(s.force[2] > 1000, name);
    const saved = world.checkpoint();
    world.step(1e-3);
    const next = world.checkpoint();
    world.restore(saved);
    world.step(1e-3);
    assert.deepEqual(world.checkpoint(), next, name);
    const b = world.handlingBristles(wheel);
    assert.ok(b.every(Number.isFinite), name);
}
// A bare rim takes a tire later; a Pac02 mount on the right side differs.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    const id = world.addBody({ mass: 10, position: [0, 0, 0.4] });
    const wheel = world.addHandlingWheel(id, rim, pac02, { tir, side: "right" });
    const left = await createSystem(module, [0, 0, -9.81]);
    const lid = left.addBody({ mass: 10, position: [0, 0, 0.4] });
    const lwheel = left.addHandlingWheel(lid, rim, pac02, { tir, side: "left" });
    assert.notDeepEqual(world.checkpoint(), left.checkpoint());
    assert.ok(world.handlingKinematics(wheel).effectiveRadius > 0);
    assert.ok(left.handlingKinematics(lwheel).effectiveRadius > 0);
    const bare = await createSystem(module, [0, 0, -9.81]);
    const bid = bare.addBody({ mass: 10, position: [0, 0, 0.4] });
    const bw = bare.addWheel(bid, rim);
    assert.throws(() => bare.handlingBristles(bw), RangeError);
    bare.fitHandling(bw, pac89);
    assert.deepEqual(bare.handlingBristles(bw), [0, 0]);
}
