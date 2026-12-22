// Mount a RigidTire through Wasm: cylinder and mesh shapes, rejection of invalid
// input, zero tire force and checkpoint restore.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL("../../data/vehicle/" + path, import.meta.url), "utf8");
const rim = await read("hmmwv/wheel/HMMWV_Wheel.json");
const cylinder = await read("hmmwv/tire/HMMWV_RigidTire.json");
const meshTire = await read("hmmwv/tire/HMMWV_RigidMeshTire.json");
const obj = await read("hmmwv/hmmwv_tire_fine.obj");

for (const [json, options] of [[cylinder, {}], [cylinder, { compiledQuirks: true, offset: 0.1 }],
    [meshTire, { mesh: obj, offset: 0.1 }]]) {
    const world = await createSystem(module, [0, 0, -9.81]);
    const spindle = world.addBody({ mass: 10, position: [0, 0, 1] });
    const initial = world.checkpoint();
    // A bad description, a bad offset and a missing mesh leave the system unchanged.
    assert.throws(() => world.addRigidWheel(spindle, rim, json.replace("RigidTire", "TMeasyTire"), options), RangeError);
    assert.throws(() => world.addRigidWheel(spindle, rim, json, { ...options, offset: Number.NaN }), RangeError);
    if (json === meshTire) assert.throws(() => world.addRigidWheel(spindle, rim, json, { offset: 0.1 }), RangeError);
    assert.deepEqual(world.checkpoint(), initial);
    const wheel = world.addRigidWheel(spindle, rim, json, options);
    const mounted = world.checkpoint();
    // The shape is taken: a second tire is rejected.
    assert.throws(() => world.addRigidWheel(spindle, rim, json, options), RangeError);
    assert.deepEqual(world.checkpoint(), mounted);
    const state = world.wheelState(wheel);
    assert.deepEqual([...state.force, ...state.moment], [0, 0, 0, 0, 0, 0]);
    world.step(1e-3);
    world.restore(mounted);
    assert.deepEqual(world.checkpoint(), mounted);
}
