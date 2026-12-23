// Wasm twin of contact_defaults.rs: the suggested envelope and safe margin of new bodies, legacy checkpoints that
// restore the automatic mode without envelope or margin, and the memory of 1,000 boxes on the Bullet path.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rs = await readFile(new URL("./contact_defaults.rs", import.meta.url), "utf8");
const legacy = Uint8Array.from(
    rs.match(/const LEGACY: &str = concat!\(([^)]*)\);/)[1].match(/"([0-9a-f]*)"/g).join("").replaceAll('"', "")
        .match(/../g).map(h => parseInt(h, 16)));

// Capture the memory of each instance that createSystem makes.
const memories = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    const instance = result.instance ?? result;
    memories.push(instance.exports.memory);
    return result;
};

// A new body has the envelope 0.03 m; a box and a cylinder the margin 0.01 m, or the clamp of a small side.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    const box = world.addBody({ mass: 1, box: [1, 1, 0.5] });
    const plate = world.addBody({ mass: 1, box: [1, 1, 0.02] });
    const disk = world.addBody({ mass: 1, cylinder: [0.5, 0.01] });
    assert.equal(world.collisionEnvelope(box), 0.03);
    assert.equal(world.meshBoxMargin(box), 0.01);
    assert.equal(world.meshBoxMargin(plate), 0.002);
    assert.equal(world.meshCylinderMargin(disk), 0.001);
    for (const bad of [-1, NaN, Infinity]) {
        assert.throws(() => world.setCollisionEnvelope(box, bad));
        assert.equal(world.collisionEnvelope(box), 0.03);
    }
}

// Legacy bytes: the automatic mode, no envelope, no rounding; the restored scene writes the same bytes.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    world.restore(legacy);
    assert.equal(world.meshContactMode(), "auto");
    for (const id of [0, 1]) assert.equal(world.collisionEnvelope(id), 0);
    assert.equal(world.meshBoxMargin(1), 0);
    assert.deepEqual(world.checkpoint(), legacy);
}

// 1,000 boxes of 0.2 m falling onto a floor, NSC with Chrono PSOR on the Bullet path: one instance stays under
// 96 MiB, and repeated steps do not grow the memory once the boxes rest.
{
    const world = await createSystem(module, [0, 0, -9.81]);
    assert.equal(world.meshContactMode(), "scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({});
    world.addBody({ fixed: true, mass: 1, box: [20, 20, 1], position: [0, 0, -0.5] });
    for (let i = 0; i < 1000; ++i) {
        const [x, y, z] = [i % 10, Math.floor(i / 10) % 10, Math.floor(i / 100)];
        world.addBody({ mass: 1, box: [0.2, 0.2, 0.2], position: [0.25 * x - 1.125, 0.25 * y - 1.125, 0.15 + 0.25 * z] });
    }
    const memory = memories.at(-1);
    for (let k = 0; k < 150; ++k) world.step(0.01);
    const settled = memory.buffer.byteLength;
    for (let k = 0; k < 50; ++k) world.step(0.01);
    const contacts = world.contacts().length;
    assert.ok(contacts > 1000, String(contacts));
    assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, String(memory.buffer.byteLength));
    assert.equal(memory.buffer.byteLength, settled);
    console.log(`1,000 boxes: ${contacts} contacts, ${(memory.buffer.byteLength / 2 ** 20).toFixed(1)} MiB`);
}
