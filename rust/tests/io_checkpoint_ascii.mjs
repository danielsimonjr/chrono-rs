// The files of ChCheckpointASCII through Wasm, against src/tests/rust/io-checkpoint-ascii.sh, which describes the table.
// Tolerance, declared before the comparison: the text is equal byte for byte and every value to the bit.
// node rust/tests/io_checkpoint_ascii.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCheckpointFile, readChronoCheckpoint, writeChronoCheckpoint } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = await readFile(new URL("io-checkpoint-ascii.txt", import.meta.url), "utf8");
const cases = Object.fromEntries(table.slice(2).split("\n@ ").map((block, i, all) => {
    const end = block.indexOf("\n");
    return [block.slice(0, end), block.slice(end + 1) + (i + 1 < all.length ? "\n" : "")];
}));
const messages = Object.fromEntries(cases.errors.trimEnd().split("\n").map(line => {
    const at = line.indexOf(" ");
    return [line.slice(0, at), line.slice(at + 1)];
}));
const fails = (call, name) => assert.throws(call, error => (assert.equal(error.message, messages[name], name), true));
async function open(type, text, options) {
    const file = await createCheckpointFile(module, type, options);
    file.readFile(text);
    return file;
}

// Whole systems.
for (const [name, constraints, stepper] of [["system-start", 11, 7], ["system-rigid", 11, 7], ["system-newmark", 2, 11], ["system-hht", 2, 12], ["system-springs", 5, 7],
    ["system-mixed", 3 * 5 + (6 + 6 + 7) + (6 + 6 + 8) + 2 + 2, 7], ["old-states"], ["old-internal"]]) {
    const file = await open("SYSTEM", cases[name]);
    const state = file.loadState();
    assert.deepEqual([state.x.length, state.v.length], file.getCounts(), name);
    assert.equal(state.timestepper, stepper, name);
    assert.equal(state.multipliers?.length, constraints, name);
    assert.equal(state.acceleration === undefined, name === "old-states");
    const again = await createCheckpointFile(module, "SYSTEM");
    again.setTime(file.getTime());
    again.saveState(state);
    assert.equal(again.writeFile(), cases[name], name);
}

// Every kind of component.
const zeros = n => Array(n).fill(0);
const components = (states = 1) => ({
    bodies: Array.from({ length: 11 }, () => ({ position: zeros(3), orientation: [1, 0, 0, 0], velocity: zeros(3), orientationRate: zeros(4) })),
    shafts: Array.from({ length: 4 }, () => zeros(2)), joints: [[], [], [], zeros(33), zeros(32)], couples: [null, 0], tsdas: [zeros(states), []],
    rsdas: [{ turns: 0, lastAngle: 0 }], bushings: 1, lin_motors: [{ state: 0 }, {}, { pos: zeros(3), speed: zeros(3) }],
    rot_motors: [{ state: 0, angle: 0 }, { angle: 0 }, { pos: zeros(2), speed: zeros(2), angle: 0 }],
    items: [2, 0].map(n => ({ x: zeros(n), v: zeros(n), acceleration: zeros(n), multipliers: [], internal: [] })),
});
const every = cases["component-every"];
const source = await open("COMPONENT", every);
const loaded = source.load(components());
const target = await createCheckpointFile(module, "COMPONENT");
target.initialize();
target.setTime(source.getTime());
target.save(loaded);
assert.equal(target.writeFile(), every);
assert.deepEqual(target.getCounts(), [92, 77]);
const values = Object.fromEntries(cases["values-component"].trimEnd().split("\n").map(line => {
    const [name, ...numbers] = line.split(" ");
    return [name, numbers.map(Number)];
}));
assert.deepEqual(loaded.shafts.flat(), values.shafts);
assert.deepEqual(loaded.tsdas[0], values.tsda);
assert.equal(loaded.rsdas[0].lastAngle + 2 * Math.PI * loaded.rsdas[0].turns, values.rsda[0]);
const interleave = ({ pos, speed }) => pos.flatMap((p, i) => [p, speed[i]]);
assert.deepEqual([...loaded.rot_motors.map(m => m.angle), ...interleave(loaded.rot_motors[2])], values.rotation);
assert.deepEqual(interleave(loaded.lin_motors[2]), values.linear);
assert.deepEqual(loaded.items[0].v, values.odes);
assert.deepEqual(loaded.items[0].x, [0, 0]);

// Individual lists can be empty. A full component still needs its joint block.
{
    const file = await createCheckpointFile(module, "COMPONENT");
    file.saveBodies([]);
    const read = await open("COMPONENT", file.writeFile());
    assert.deepEqual(read.loadBodies([]), []);
    assert.throws(() => read.load({}));
}

// Reuse one reader across A, B and A. An invalid header must leave the pending input untouched.
{
    const system = await createCheckpointFile(module, "SYSTEM");
    for (const name of ["system-start", "system-rigid", "system-start"]) {
        const fresh = await open("SYSTEM", cases[name]);
        system.readFile(cases[name]);
        assert.throws(() => system.readFile("SYSTEM\n99\n1\n"));
        assert.equal(system.getTime(), fresh.getTime());
        assert.deepEqual(system.loadState(), fresh.loadState());
        assert.throws(() => system.loadState());
    }
    const changed = structuredClone(loaded);
    changed.bodies[0].position[0] = 9;
    changed.shafts[0] = [2, -4];
    changed.rsdas[0].turns = 5;
    const writer = await createCheckpointFile(module, "COMPONENT");
    writer.setTime(2.25);
    writer.save(changed);
    const reader = await createCheckpointFile(module, "COMPONENT");
    for (const text of [every, writer.writeFile(), every]) {
        const fresh = await open("COMPONENT", text);
        reader.readFile(text);
        for (const invalid of ["COMPONENT\n99\n1\n", "COMPONENT\n99\n1 0\n", "COMPONENT\n1e-400\n0 0\n1 0\n"])
            assert.throws(() => reader.readFile(invalid));
        assert.equal(reader.getTime(), fresh.getTime());
        assert.deepEqual(reader.load(components()), fresh.load(components()));
        assert.throws(() => reader.load(components()));
    }
}
for (const row of ["1-2", "1+2", "1.5.2", "1 1e-400", "1e400 2"]) {
    const reader = await open("COMPONENT", `COMPONENT\n0\n1 1\n${row}\n1 0\n`);
    assert.throws(() => reader.loadShafts([[7, -4]]), RangeError, row);
}
{
    const reader = await open("COMPONENT", "COMPONENT\n+5e-324\n1 1\n-5e-324 0e-400\n1 0\n");
    assert.equal(reader.getTime(), Number.MIN_VALUE);
    assert.deepEqual(reader.loadShafts([[0, 0]]), [[-Number.MIN_VALUE, 0]]);
}
for (const line of ["1 0junk", "1 0 999", "bad", "4 1 0 1 x123", "4 1 0 1 x1g"]) {
    const reader = await open("COMPONENT", `COMPONENT\n0\n0 0\n${line}\n`);
    const joints = [["xab"]];
    assert.throws(() => reader.loadJoints(joints), /Malformed checkpoint data block/, line);
    assert.deepEqual(joints, [["xab"]]);
}

// One list after another gives the same file.
{
    const c = components();
    const read = await open("COMPONENT", every), write = await createCheckpointFile(module, "COMPONENT");
    write.setTime(read.getTime());
    write.saveBodies(read.loadBodies(c.bodies));
    write.saveShafts(read.loadShafts(c.shafts));
    write.saveJoints(read.loadJoints(c.joints));
    write.saveCouples(read.loadCouples(c.couples));
    write.saveLinSprings(read.loadLinSprings(c.tsdas));
    write.saveRotSprings(read.loadRotSprings(c.rsdas));
    write.saveBodyBodyLoads(read.loadBodyBodyLoads(c.bushings));
    write.saveLinMotors(read.loadLinMotors(c.lin_motors));
    write.saveRotMotors(read.loadRotMotors(c.rot_motors));
    write.saveItems(read.loadItems(c.items));
    assert.equal(write.writeFile(), every);
}
{
    const none = await createCheckpointFile(module, "COMPONENT");
    none.setTime(0.1);
    none.save({});
    assert.equal(none.writeFile(), cases["component-empty"]);
}

// The bodies and shafts of writeChronoCheckpoint, with the same numbers.
{
    const lines = every.split("\n");
    const text = `COMPONENT\n${lines[1]}\n81 70\n${lines.slice(3, 18).join("\n")}\n1 0\n`;
    assert.equal(await writeChronoCheckpoint(module, await readChronoCheckpoint(module, text)), text);
}

// The states of a spring: a line, or a column as compiled.
{
    const text = cases["component-two-states"];
    const read = await open("COMPONENT", text);
    const c = read.load(components(2));
    for (const compiledQuirks of [false, true]) {
        const file = await createCheckpointFile(module, "COMPONENT", { compiledQuirks });
        file.setTime(read.getTime());
        file.save(c);
        assert.equal(file.writeFile() === text, compiledQuirks);
        assert.deepEqual((await open("COMPONENT", file.writeFile())).load(components(2)), c);
    }
    const compiled = await open("COMPONENT", text, { compiledQuirks: true });
    assert.throws(() => compiled.load(components(2)));
}

// Single values.
{
    const file = await createCheckpointFile(module, "COMPONENT");
    file.setTime(-2.5);
    for (const v of [1 / 3, -0, 1e300]) file.saveDouble(v);
    file.saveInteger(-2147483647);
    file.saveVector([1.5, -2e-7, 1 / 7]);
    file.saveVector([]);
    file.saveVector3([0.1, 1e-300, 3]);
    file.saveQuaternion([0.5, -0.5, 0.1, 1e22]);
    assert.equal(file.writeFile(), cases["component-values"]);
    const read = await open("COMPONENT", file.writeFile());
    assert.equal(read.getTime(), -2.5);
    assert.ok([1 / 3, -0, 1e300].every(v => Object.is(read.loadDouble(), v)));
    assert.throws(() => read.loadVector3());
    assert.equal(read.loadInteger(), -2147483647);
    assert.throws(() => read.loadVector(2));
    assert.deepEqual(read.loadVector(3), [1.5, -2e-7, 1 / 7]);
    assert.deepEqual(read.loadVector(0), []);
    assert.deepEqual(read.loadVector3(), [0.1, 1e-300, 3]);
    assert.deepEqual(read.loadQuaternion(), [0.5, -0.5, 0.1, 1e22]);
    assert.throws(() => read.loadDouble());
    const before = file.writeFile();
    for (const bad of [() => file.saveDouble(NaN), () => file.saveInteger(0.5), () => file.saveInteger(2 ** 31), () => file.saveVector([1, "2"]),
        () => file.saveVector3([1, 2]), () => file.setTime(Infinity), () => file.saveJoints([["y"]]), () => file.saveJoints([["x0a 1"]]),
        () => file.saveJoints([["x0"]]), () => file.saveCouples([true]), () => file.saveLinMotors([{ pos: [1, 2, 3] }]),
        () => file.saveBodyBodyLoads(-1), () => file.saveBodies([{ position: [0, 0, 0], orientation: [2, 0, 0, 0], velocity: [0, 0, 0],
            orientationRate: [0, 0, 0, 0] }])]) assert.throws(bad, undefined, bad.toString());
    assert.equal(file.writeFile(), before);
    // Bytes in a block.
    const bytes = await createCheckpointFile(module, "COMPONENT");
    bytes.saveJoints([[1.5, "x0aff"], []]);
    assert.ok(bytes.writeFile().endsWith("\n5 1 0 2 1.5 x0aff\n"));
    assert.deepEqual((await open("COMPONENT", bytes.writeFile())).loadJoints([[0, "x"], []]), [[1.5, "x0aff"], []]);
}

// The messages of the C++ exceptions; the file and the counts stay.
const cut = n => `${every.trimEnd().split("\n").slice(0, -n).join("\n")}\n`;
const swap = (c, list, i, j) => ([c[list][i], c[list][j]] = [c[list][j], c[list][i]], c);
for (const [name, text, c] of [["missing-item", cut(1), components()], ["missing-motor", cut(3), components()], ["missing-rsda", cut(10), components()],
    ["missing-joints", cut(13), components()], ["item-size", every, swap(components(), "items", 0, 1)],
    ["joint-kind", every, swap(components(), "joints", 0, 3)]]) {
    const file = await open("COMPONENT", text);
    fails(() => file.load(c), name);
    assert.deepEqual(file.loadBodies(c.bodies), loaded.bodies);
}
{
    const file = await open("SYSTEM", cases["system-rigid"]);
    fails(() => file.loadState([21, 18]), "states");
    fails(() => file.saveDouble(1), "not-component");
    fails(() => file.readFile(every), "file-type");
    assert.equal(file.loadState([35, 30]).x.length, 35);
    const short = cases["system-rigid"].trimEnd();
    const truncated = await open("SYSTEM", `${short.slice(0, short.lastIndexOf(" "))}\n`);
    fails(() => truncated.loadState(), "truncated");
    // A file that was cut, and numbers that no save writes; C++ takes them, as the compiled reader does.
    await assert.rejects(open("SYSTEM", short), RangeError);
    await open("SYSTEM", short, { compiledQuirks: true });
    for (const [line, asCompiled] of [["2 0 0", true], ["2 0 nan", false], ["2 0.5 0", true]]) {
        for (const compiledQuirks of [false, true]) {
            const spring = await open("COMPONENT", `COMPONENT\n0\n0 0\n${line}\n`, { compiledQuirks });
            const load = () => spring.loadRotSprings([{ turns: 0, lastAngle: 0 }]);
            if (line === "2 0 0" || (compiledQuirks && asCompiled)) assert.equal(load()[0].turns, 0);
            else assert.throws(load, RangeError, line);
        }
    }
    for (const counts of [[-1, 0], [0.5, 0], [0, 1e300]]) assert.throws(() => file.loadState(counts), undefined, `${counts}`);
    const closed = await createCheckpointFile(module, "COMPONENT");
    fails(() => closed.loadDouble(), "not-open");
    assert.deepEqual([file.format, file.type, closed.type], [messages.format, messages.system, messages.component]);
    await assert.rejects(createCheckpointFile(module, "OTHER"));
    assert.throws(() => closed.readFile("COMPONENT é\n0\n0 0\n"));
}

// The largest text of one call, 2^22 bytes, and one byte more; numbers that grow in the record are refused.
{
    const encoder = new TextEncoder();
    const call = async (options, text) => {
        const { exports: wasm } = await WebAssembly.instantiate(module);
        const [head, body] = [encoder.encode(JSON.stringify(options)), encoder.encode(text)];
        const offset = wasm.input_buffer(head.length + body.length) >>> 0;
        const buffer = new Uint8Array(wasm.memory.buffer, offset, head.length + body.length);
        buffer.set(head);
        buffer.set(body, head.length);
        const n = wasm.chrono_io_checkpoint(head.length) >>> 0;
        const record = n && JSON.parse(new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n)));
        const mebibytes = wasm.memory.buffer.byteLength / 2 ** 20;
        assert.ok(mebibytes < 96, `${mebibytes} MiB`);
        return { record, mebibytes };
    };
    const limit = 1 << 22;
    for (const number of ["0\n", "0.12345678901234567\n"]) {
        const n = Math.floor(limit / number.length);
        const text = number.repeat(n).padEnd(limit);
        const { record, mebibytes } = await call({ type: "SYSTEM", method: "LoadState", value: [n, 0] }, number.repeat(n - 1).padEnd(limit - number.length) + number);
        assert.ok("error" in record || record.value.value.x.length === n);
        console.log(`text of ${text.length} bytes, ${n} numbers: ${mebibytes.toFixed(1)} MiB`);
        assert.ok("error" in (await call({ type: "SYSTEM", method: "LoadState", value: [n, 0] }, `${text} `)).record);
    }
    const n = 53000, state = { x: [], v: Array.from({ length: n }, (_, i) => Math.sin(i)) };
    const saved = await call({ type: "SYSTEM", method: "SaveState", value: state }, "");
    assert.deepEqual(saved.record.value.counts, [0, n]);
    const large = "1e300\n".repeat(60000);
    assert.ok("error" in (await call({ type: "SYSTEM", method: "LoadState", value: [60000, 0] }, large)).record);
    // Options of 2 MiB, the most values that fit in them, and one byte more.
    const start = '{"type":"SYSTEM","method":"SaveState","value":{"v":[],"x":[0', end = "]}}";
    const size = 2 << 20;
    const options = `${start}${",0".repeat((size - start.length - end.length) / 2)}${end}`;
    for (const extra of [0, 1]) {
        const { exports: wasm } = await WebAssembly.instantiate(module);
        const bytes = encoder.encode(options.padEnd(size + extra));
        const offset = wasm.input_buffer(bytes.length) >>> 0;
        new Uint8Array(wasm.memory.buffer, offset, bytes.length).set(bytes);
        assert.equal(wasm.chrono_io_checkpoint(bytes.length) > 0, extra === 0);
        const mebibytes = wasm.memory.buffer.byteLength / 2 ** 20;
        assert.ok(mebibytes < 96, `${mebibytes} MiB`);
        console.log(`options of ${bytes.length} bytes: ${mebibytes.toFixed(1)} MiB`);
    }
    // The largest options together with the largest text: the most memory of one call.
    const both = await call(JSON.parse(options), "SYSTEM\n0\n0 0\n".padEnd(limit - 1) + "\n");
    assert.equal(both.record.value.counts[0], (size - start.length - end.length) / 2 + 1 | 0);
    console.log(`options and text at their limits: ${both.mebibytes.toFixed(1)} MiB`);
}
console.log("io_checkpoint_ascii: 12 files equal byte for byte, 14 messages");
