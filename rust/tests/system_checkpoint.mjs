// ChCheckpoint::Save and Load of a whole system through Wasm, against the SYSTEM files of src/tests/rust/io-checkpoint-ascii.sh.
// Tolerance, declared before the comparison: files are equal byte for byte and continued runs to the bit; the bodies of
// the run that C++ continued to 6e-13 (measured 6.1e-14), relative or absolute below 1.
// node rust/tests/system_checkpoint.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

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

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
function rotate([w, ...u], v) {
    const t = cross(u, v).map(x => 2 * x), c = cross(u, t);
    return v.map((x, i) => x + w * t[i] + c[i]);
}
function turn(angle, axis) {
    const n = Math.hypot(...axis);
    return [Math.cos(angle / 2), ...axis.map(x => x / n * Math.sin(angle / 2))];
}
function add(sys, mass, position, orientation, velocity, spin) {
    const body = sys.addBody({ mass, position, inertia: [0.2, 0.3, 0.45].map(x => x * mass) });
    sys.setOrientation(body, orientation);
    sys.setVelocity(body, velocity);
    sys.setAngularVelocity(body, rotate(orientation, spin));
}
const none = [1, 0, 0, 0], zero = [0, 0, 0];
async function rods(type, settings) {
    const sys = await createSystem(module, [0.3, -9.81, 0.7]);
    sys.addBody({ mass: 1, fixed: true });
    add(sys, 1.5, [0.8, -0.1, 0.2], turn(0.7, [1, 2, -1]), [0, 0.4, 0.8], [1.5, -0.5, 2.5]);
    add(sys, 2, [-2, 1, 0.5], turn(-1.1, [0, 1, 3]), [0.1, 3, -0.2], [3, 0.2, -0.4]);
    add(sys, 0.7, [1.9, -0.4, 0.1], none, zero, [-1, 2, 0.5]);
    sys.addDistanceLink(0, 1, zero, [0.8, -0.1, 0.2]);
    sys.addDistanceLink(1, 3, [0.9, -0.1, 0.2], [1.8, -0.4, 0.1]);
    sys.setTimestepperType(type);
    if (settings) sys.setImplicitStepper(settings);
    return sys;
}
async function springs() {
    const sys = await createSystem(module, [0, -9.8, 0]);
    sys.addBody({ mass: 1, fixed: true });
    add(sys, 1, zero, none, zero, [0, 0, 130]);
    add(sys, 1, [1.2, -0.5, 0.3], none, zero, [0.5, 0.25, -1]);
    sys.addSpringAt(2, 0, zero, [1, 1, 0], 1, 50, 0);
    sys.addTorsion(1, 0, [0, 0, 1], 1, 0);
    sys.addLockRevolute(1, 0, zero, none);
    return sys;
}
// The rods with a ball joint and a rigid joint, whose multipliers a step keeps.
async function rigid() {
    const sys = await rods("EULER_IMPLICIT_LINEARIZED");
    add(sys, 1.2, [0, 0.5, 2], turn(0.4, [2, -1, 1]), zero, zero);
    add(sys, 0.4, [0.1, 1, 2.3], turn(-0.9, [1, 1, 5]), zero, zero);
    sys.addLockSpherical(4, 0, [0, 0, 2]);
    sys.addWeld(4, 5, [0.1, 0.9, 2.2]);
    return sys;
}
const scenes = {
    newmark: [() => rods("NEWMARK"), 12, 1e-2, 4],
    hht: [() => rods("HHT", { alpha: -0.2, maxIterations: 50, stateTolerance: 1e-7, multiplierTolerance: 1e-7, stepControl: true }), 25, 1e-2, 4],
    springs: [springs, 60, 1e-3, 3],
    // The file of C++ has the same states and constraints; its joints start with turned markers, so only the bytes compare.
    rigid: [rigid, 40, 1e-2, 6],
    start: [rigid, 0, 1e-2, 6],
};
const run = (sys, steps, h) => { for (let i = 0; i < steps; i++) sys.step(h); };
const state = (sys, n) => [sys.time, ...Array.from({ length: n }, (_, i) => [sys.state(i), sys.acceleration(i)])];

let worst = 0;
for (const [name, [make, steps, h, bodies]] of Object.entries(scenes)) {
    // The file of C++.
    const file = cases[`system-${name}`];
    const sys = await make();
    sys.loadSystemCheckpoint(file);
    assert.equal(sys.saveSystemCheckpoint(), file, name);
    if (make !== rigid) run(sys, 20, h);
    if (make !== rigid) cases[`end-${name}`].trimEnd().split("\n").forEach((line, i) => {
        const expected = line.split(" ").map(Number);
        const { position, orientation, velocity } = sys.state(i);
        for (const [k, value] of [...position, ...orientation, ...velocity].entries())
            worst = Math.max(worst, Math.abs(value - expected[k]) / Math.max(1, Math.abs(expected[k])));
    });

    // A file of the port, loaded into another instance.
    const own = await make();
    run(own, steps, h);
    const text = own.saveSystemCheckpoint();
    if (name === "rigid") {
        // The multipliers of the ball and of the rigid joint are behind those of the two rods.
        const line = text.split("\n")[3 + 35 + 30].split(" ").map(Number);
        const at = line.indexOf(11, 31 + line[31]);
        assert.ok(line.slice(at + 1, at + 12).every(l => l !== 0));
    }
    const copy = await make();
    copy.loadSystemCheckpoint(text);
    for (let i = 0; i < 20; i++) {
        assert.deepEqual(state(copy, bodies), state(own, bodies), `${name} ${i}`);
        run(own, 1, h);
        run(copy, 1, h);
    }
    // Without the quaternion derivatives, accelerations and history the run is another one.
    const states = await make();
    states.loadSystemCheckpoint(text.split("\n").slice(0, 3 + 13 * (bodies - 1)).join("\n") + "\n");
    run(states, 20, h);
    assert.notDeepEqual(state(states, bodies), state(own, bodies), name);
}
assert.ok(worst > 0 && worst <= 6e-13, `end ${worst}`);

// Load scatters the multipliers of the file, so the reaction of a lock joint is there without a step.
{
    const sys = await springs();
    sys.loadSystemCheckpoint(cases["system-springs"]);
    // Adding zero makes a zero of the minus signs of the file.
    assert.deepEqual(sys.linkMultipliers(0).map(l => l + 0), [0, 9.8, 0, 0, 0]);
    const own = await springs();
    run(own, 60, 1e-3);
    const [a, b] = [sys, own].map(s => s.linkReactions(0));
    a.forEach((side, i) => side.force.forEach((f, k) => {
        assert.ok(Math.abs(f - b[i].force[k]) <= 2e-15, `${f} ${b[i].force[k]}`);
        assert.ok(Math.abs(side.centerTorque[k] - b[i].centerTorque[k]) <= 2e-15);
    }));
}

// Refused files leave the system.
{
    const sys = await springs();
    run(sys, 3, 1e-3);
    const before = [state(sys, 3), sys.saveSystemCheckpoint()];
    const refuse = (text, message) => {
        assert.throws(() => sys.loadSystemCheckpoint(text), error => error instanceof RangeError && (!message || error.message === message));
        assert.deepEqual([state(sys, 3), sys.saveSystemCheckpoint()], before);
    };
    const good = cases["system-springs"];
    refuse(cases["system-hht"], messages.states);
    refuse(cases["component-every"], messages["file-type"]);
    refuse(`${good.slice(0, good.trimEnd().lastIndexOf(" "))}\n`, messages.truncated);
    refuse(good.trimEnd());
    refuse(good.trimEnd().slice(0, -1));
    refuse(good.replace(" 4 2 -1 ", " 4 2 0.5 "));
    refuse(good.replace(" 4 2 -1 ", " 4 2 nan "));
    refuse(good.replace(" 4 2 -1 ", " 4 2 2147483648 "));
    refuse(good.replace("SYSTEM\n", "SYSTEM\n-"));
    refuse("");
    refuse(null);
    refuse("SYSTEM\n\ud800");
    refuse(`${good}1 5\n`);
    sys.addLockRevolute(2, 0, zero, none);
    assert.throws(() => sys.loadSystemCheckpoint(good), { message: messages.constraints });
    sys.setSleepingAllowed(true);
    assert.throws(() => sys.saveSystemCheckpoint(), { message: messages["unsupported-system"].replace("System", "Sleeping body") });
}

// The largest system and text, and one more, within 96 MiB.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const memory = () => wasm.memory.buffer.byteLength / 2 ** 20;
    const input = bytes => {
        const at = wasm.input_buffer(bytes.length) >>> 0;
        new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
    };
    const record = size => JSON.parse(new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size)));
    wasm.reset(0, -9.81, 0);
    for (let i = 0; i < 8192; i++) {
        const body = wasm.add_body(1, i / 3, 1 / 7, -i / 7, false, 0);
        wasm.set_vector(body, 1, 1 / 3, i / 9, -1 / 7);
    }
    assert.equal(wasm.step(1 / 300), 1);
    assert.equal(wasm.step(1 / 300), 1);
    const start = memory();
    const { value } = record(wasm.system_save_checkpoint());
    const bytes = new TextEncoder().encode(value);
    const saved = memory();
    input(bytes);
    assert.deepEqual(record(wasm.system_load_checkpoint()), { value: null });
    const loaded = memory();
    const again = record(wasm.system_save_checkpoint()).value;
    assert.equal(again, value);
    const limit = 16 * 1024 * 1024;
    const wide = new Uint8Array(limit + 1).fill(32);
    wide.set(bytes);
    wide[limit - 1] = 10;
    input(wide.subarray(0, limit));
    assert.deepEqual(record(wasm.system_load_checkpoint()), { value: null });
    const wideMemory = memory();
    // Lines of one-digit numbers: the internal state, and the line behind it.
    const dense = {};
    for (const [name, lines] of [["internal", 0], ["further", 1]]) {
        const text = new TextEncoder().encode(value.split("\n").slice(0, 3 + 13 * 8192 + lines).join("\n") + "\n");
        const count = Math.floor((limit - text.length - 10) / 2);
        wide.fill(32);
        wide.set(text);
        wide.set(new TextEncoder().encode(`${count} ${"0 ".repeat(count)}`), text.length);
        wide[limit - 1] = 10;
        input(wide.subarray(0, limit));
        assert.ok(record(wasm.system_load_checkpoint()).error);
        dense[name] = memory();
    }
    input(wide);
    assert.equal(wasm.system_load_checkpoint(), 0);
    wasm.add_body(1, 0, 0, 0, false, 0);
    assert.match(record(wasm.system_save_checkpoint()).error, /8192/);
    input(bytes);
    assert.match(record(wasm.system_load_checkpoint()).error, /8192/);
    const peak = Math.max(...Object.values(dense), saved, loaded, wideMemory, memory());
    assert.ok(peak < 96, `${peak} MiB`);
    console.log(`system checkpoint: ${Object.keys(scenes).length} scenes, end error ${worst}, a file of ${(bytes.length / 2 ** 20).toFixed(1)} MiB, peak ${peak} MiB (${start} before)`);
}
