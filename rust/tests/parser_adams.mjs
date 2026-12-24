// Adams part IDs, signed attachment frames, and first-step velocities
// measured by src/tests/rust/parser-adams.sh with ChParserAdams.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseAdams } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("parser-adams.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 26);
const kinds = ["revolute", "prismatic", "cylindrical", "spherical", "universal"];
const pose = ({ position, rotation, orientation }) => [...position, ...(rotation ?? orientation)];
const close = (actual, expected) => {
    assert.equal(actual.length, expected.length);
    actual.forEach((value, i) => assert.ok(Math.abs(value - expected[i]) < 1e-11, value + " vs " + expected[i]));
};
const read = name => readFile(new URL("../../data/testing/joints/adams_models/" + name + ".adm", import.meta.url), "utf8");
let trial = 0;
for (const [stem, count] of [
    ["Revolute", 2], ["Spherical", 2], ["Prismatic", 3], ["Cylindrical", 3], ["Universal", 3],
]) {
    for (let k = 1; k <= count; k++) {
        const name = "test_" + stem + "_Case0" + k;
        const deck = await parseAdams(source, await read(name));
        const { world, parts, joints } = deck;
        assert.equal(deck.name, name);
        assert.deepEqual(parts.map(part => part.id), ["01", "02"]);
        assert.deepEqual(joints.map(joint => joint.id), ["1"]);
        const [j] = joints;
        assert.deepEqual([j.first, j.second], [0, 1]);
        assert.equal(world.time, 0);
        for (const [i, part] of parts.entries()) {
            const row = rows[2 * trial + i];
            assert.equal(row.length, 56);
            close([trial, parts.length, joints.length, ...deck.gravity,
                Number(j.id), kinds.indexOf(j.kind), Number(parts[j.first].id), Number(parts[j.second].id),
                ...pose(j.firstFrame), ...pose(j.secondFrame), ...j.firstAxis, ...j.secondAxis,
                Number(part.id), Number(part.fixed), part.mass, ...part.inertia,
                ...pose(part.com), ...pose(world.referenceFrame(i))], row.slice(0, 50));
            close(pose(world.state(i)), row.slice(36, 43));
        }
        world.setChronoPsorSettings({ maxIterations: 2048 });
        const initial = world.checkpoint();
        world.step(0.005);
        for (const i of [0, 1]) {
            const { velocity, angularVelocity } = world.state(i);
            close([...velocity, ...angularVelocity], rows[2 * trial + i].slice(50));
        }
        const stepped = world.state(1);
        world.restore(initial);
        world.step(0.005);
        assert.deepEqual(world.state(1), stepped);
        trial++;
    }
}
assert.equal(trial, 13);
const example = await read("test_Revolute_Case01");
const antipodal = await parseAdams(source, example.replace("180D, 90D, 180D", "180D, 90D, -180D"));
assert.ok(antipodal.joints[0].firstFrame.rotation[0] > 0);
assert.deepEqual(antipodal.joints[0].secondFrame, antipodal.joints[0].firstFrame);
const dangling = example.replace("I = 0102", "I = 9999");
const tiny = example.replace("MASS = 1", "MASS = 0." + "0".repeat(318) + "1");
for (const invalid of [null, "", tiny, dangling, example.replace("REVOLUTE", "RACKPIN"),
    example.replace("MASS = 1", "MASS = -1"), example.repeat(2), "x".repeat(4 * 1024 * 1024 + 1)]) {
    await assert.rejects(parseAdams(source, invalid), RangeError);
}

// The raw API must retain the old world even when resolving markers fails.
const { exports: wasm } = await WebAssembly.instantiate(source);
const load = text => {
    const bytes = new TextEncoder().encode(text);
    const offset = wasm.input_buffer(bytes.length);
    new Uint8Array(wasm.memory.buffer, offset, bytes.length).set(bytes);
    return wasm.parse_adams();
};
assert.equal(load(example), 53);
assert.equal(wasm.step(0.005), 1);
const speed = wasm.state(1, 5);
assert.ok(speed < 0);
assert.equal(load(dangling), 0);
assert.equal(load(tiny), 0);
assert.equal(wasm.body_count(), 2);
assert.equal(wasm.time(), 0.005);
assert.equal(wasm.state(1, 5), speed);
