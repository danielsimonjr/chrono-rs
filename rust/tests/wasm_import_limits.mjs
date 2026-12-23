// Inputs of the OpenSim and TurtleBot importers and the shared value buffer in Wasm. parse_opensim and turtlebot_init refuse more than 8 MiB of
// text, the largest accepted inputs stay below 96 MiB of Wasm memory, and the actuators of an OpenSim model act only
// on the world that its import installed: after reset (or another import) with the same body count, or after the
// restore of a checkpoint of another world, they are refused.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseOpenSim } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const LIMIT = 8 * 2 ** 20;
const MEMORY = 96 * 2 ** 20;
const deck = await readFile(new URL("parser-opensim-actuators.osim", import.meta.url), "utf8");

// The model of an import and its world.
const { applyActuators, world } = await parseOpenSim(module, deck);
applyActuators([1, 1, 1, 1]);
world.step(0.002);
const checkpoint = world.checkpoint();
world.step(0.002);
world.restore(checkpoint);
applyActuators([1, 1, 1, 1]);
// A world of the same body count from reset: the actuators no longer apply, and the world keeps no load.
world.reset([0, -9.81, 0]);
for (let i = 0; i < 3; i++) world.addBody({ mass: 1, position: [i, 0, 0] });
assert.throws(() => applyActuators([1, 1, 1, 1]), RangeError);
world.step(0.01);
assert.deepEqual(world.state(1).velocity.map(v => Math.round(v * 1e12) / 1e12), [0, -0.0981, 0]);
// A checkpoint of that other world, restored over a new import of the model, is refused too: its bodies are not the
// bodies of the model.
const other = world.checkpoint();
const second = await parseOpenSim(module, deck);
second.world.restore(other);
assert.throws(() => second.applyActuators([1, 1, 1, 1]), RangeError);
second.world.step(0.01);
assert.deepEqual(second.world.state(1).velocity.map(v => Math.round(v * 1e12) / 1e12), [0, -0.1962, 0]);

// Raw exports with one byte above the limit, then with the largest accepted inputs.
async function raw() {
    return (await WebAssembly.instantiate(module, {})).exports;
}
function write(wasm, bytes) {
    const at = wasm.input_buffer(bytes.length) >>> 0;
    assert.ok(at !== 0);
    new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
}
function fill(text, length) {
    const bytes = new Uint8Array(length).fill(0x20);
    bytes.set(new TextEncoder().encode(text).subarray(0, length));
    return bytes;
}
// OpenSim: a chain of copies of the second body of double_pendulum.osim, as many as the XML reader takes (100,000
// nodes), padded with spaces to the limit.
const pendulum = await readFile(new URL("../../data/opensim/double_pendulum.osim", import.meta.url), "utf8");
const first = pendulum.indexOf('<Body name="rod2">');
const template = pendulum.slice(first, pendulum.indexOf("</Body>", first) + 7).replace(/<!--[^]*?-->/g, "")
    .replace(/<VisibleObject>[^]*<\/VisibleObject>/, "");
// The torque actuator of the file drives q2: the last copy keeps that name.
const body = (i, count) => template.replace('name="rod2"', `name="b${i}"`)
    .replace("<parent_body>rod1<", `<parent_body>${i ? `b${i - 1}` : "rod1"}<`)
    .replace('name="pin2"', `name="j${i}"`).replace('name="q2"', i === count - 1 ? 'name="q2"' : `name="qb${i}"`);
const chain = count => pendulum.slice(0, first) + Array.from({ length: count }, (_, i) => body(i, count)).join("") +
    pendulum.slice(pendulum.lastIndexOf("</Body>") + 7);
for (const [count, length, accepted] of [[3100, LIMIT, true], [3100, LIMIT + 1, false], [3200, LIMIT, false]]) {
    const text = chain(count);
    assert.ok(text.length < LIMIT);
    const wasm = await raw();
    write(wasm, fill(text, length));
    const size = wasm.parse_opensim();
    const memory = wasm.memory.buffer.byteLength;
    console.log(`parse_opensim ${count} bodies, ${length} bytes: ${size ? "accepted" : "refused"}, ` +
        `${(memory / 2 ** 20).toFixed(1)} MiB`);
    assert.equal(size !== 0, accepted);
    assert.ok(memory < MEMORY);
}
// TurtleBot: eight meshes of a fan of triangles up to the limit.
const fan = n => {
    let text = "";
    for (let i = 0; i <= n; i++) {
        const a = 2 * Math.PI * i / n;
        text += `v ${Math.cos(a).toFixed(6)} ${Math.sin(a).toFixed(6)} ${i % 2 ? 0.1 : -0.1}\n`;
    }
    text += "v 0 0 1\nv 0 0 -1\n";
    for (let i = 1; i <= n; i++) text += `f ${i} ${i + 1} ${n + 2}\nf ${i + 1} ${i} ${n + 3}\n`;
    return text;
};
const meshes = Array.from({ length: 8 }, () => fan(16500)).join("\0");
assert.ok(meshes.length < LIMIT && meshes.length > 0.9 * LIMIT, `${meshes.length}`);
for (const length of [LIMIT, LIMIT + 1]) {
    const wasm = await raw();
    // Trailing spaces end the last mesh.
    write(wasm, fill(meshes, length));
    const ok = wasm.turtlebot_init(0, 0, 0, 1, 0, 0, 0, -9.81);
    const memory = wasm.memory.buffer.byteLength;
    console.log(`turtlebot_init ${length} bytes: ${ok ? "accepted" : "refused"}, ${(memory / 2 ** 20).toFixed(1)} MiB`);
    assert.equal(!!ok, length === LIMIT);
    assert.ok(memory < MEMORY);
}
// The shared value buffer of the geometry exports: mesh_values takes at most 2^23 values (64 MiB). One value more is
// refused and keeps the buffer and its contents.
{
    const wasm = await raw();
    const most = (64 << 20) / 8;
    const at = wasm.mesh_values(most) >>> 0;
    assert.ok(at !== 0);
    const values = new Float64Array(wasm.memory.buffer, at, most);
    values[0] = 1.5;
    values[most - 1] = -2.5;
    assert.ok(wasm.memory.buffer.byteLength < MEMORY, `${wasm.memory.buffer.byteLength} bytes`);
    assert.equal(wasm.mesh_values(most + 1), 0);
    assert.equal(wasm.mesh_values(2 ** 32 - 1), 0);
    const kept = new Float64Array(wasm.memory.buffer, at, most);
    assert.deepEqual([kept[0], kept[most - 1]], [1.5, -2.5]);
    assert.ok(wasm.memory.buffer.byteLength < MEMORY);
}
console.log("wasm_import_limits.mjs: all checks passed");
