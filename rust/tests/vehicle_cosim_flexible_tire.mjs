// The flexible tire node of the vehicle co-simulation through Wasm (createCosimReplay with flexibleTire) against the
// table of vehicle_cosim_flexible_tire.rs (src/tests/rust/vehicle-cosim-flexible-tire.sh): the messages, the output
// files and the two texts of the node; then the rejections and the memory of the largest file.
// Usage: node rust/tests/vehicle_cosim_flexible_tire.mjs WASM
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { readFileSync, writeFileSync } from "node:fs";
import { createCosimReplay } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const table = readFileSync(new URL("vehicle-cosim-flexible-tire.csv", import.meta.url), "utf8").trim().split("\n");
const cases = [];
for (const line of table) {
    const [kind, name, ...f] = line.split(",");
    if (kind === "C") cases.push({ exchanges: Number(f[0]), stepSize: Number(f[1]), rows: [], files: {} });
    const at = cases.at(-1);
    if (kind === "J") at.spec = Buffer.from(f[0], "hex").toString("utf8");
    else if (kind === "M") at.rows.push(line);
    else if ("KLV".includes(kind)) at.files[kind + name] = Buffer.from(f[0], "hex").toString("utf8");
}

// Compare two texts word by word: equal words, or numbers within `absolute` or one unit of the sixth digit.
function sameText(got, want, absolute) {
    const [a, b] = [got, want].map(t => t.split(/\s+/));
    assert.equal(got.split("\n").length, want.split("\n").length);
    assert.equal(a.length, b.length);
    a.forEach((word, i) => {
        if (word === b[i]) return;
        const [x, y] = [Number(word), Number(b[i])];
        assert.ok(Math.abs(x - y) <= Math.max(absolute, 1.001e-5 * Math.abs(y)), `${word} | ${b[i]}`);
    });
}

// Answer the receives of the node from the recorded calls (op 1 receives, op 2 gathers).
function feed(node, calls) {
    const next = op => {
        while (Number(calls[0][3]) !== op) calls.shift();
        return calls.shift();
    };
    for (let op = node.poll(); op !== null; op = node.poll()) {
        if (op.kind === "send") continue;
        if (op.kind === "gather") {
            node.deliverGathered(next(2).slice(9).map(Number));
            continue;
        }
        const [, , , , peer, tag, datatype, , ...values] = next(1);
        const payload = new Uint8Array((Number(datatype) === 0 ? Int32Array : Float64Array).from(values.map(Number)).buffer);
        const frame = new Uint8Array(5 + payload.length);
        new DataView(frame.buffer).setInt32(0, Number(tag), true);
        frame[4] = Number(datatype);
        frame.set(payload, 5);
        node.deliver(Number(peer), frame);
    }
}
const open = (c, more = {}) => createCosimReplay(wasm, c.rows.join("\n"), 2, {
    stepSize: 1e-3, flexibleTire: { spec: c.spec, stepSize: c.stepSize, compiledQuirks: true, ...more },
});

// Bounds of the largest spindle force component (N, N m) and of the other values (m, m/s, kg), at most ten times the
// measured errors beside them, and of the files as in the Rust test.
const BOUNDS = [
    [1.5e-8, 2e-11], // 1.8e-9, 2.1e-12
    [2e-5, 1e-8], // 2.4e-6, 1.2e-9
    [9e-2, 2e-6], // 9.3e-3, 2.0e-7
    [0.5, 1e-5], // 5.8e-2, 1.0e-6
    [9e-2, 2e-6], // 9.3e-3, 2.0e-7
];
const FILES = [6e-5, 0.2, 1e-9];
for (const [k, c] of cases.entries()) {
    const node = await open(c, { pressure: k !== 4 });
    const calls = c.rows.map(r => r.split(","));
    node.initialize();
    feed(node, calls);
    let results = "";
    for (let i = 0; i < c.exchanges; i++) {
        node.synchronize(i, i * 1e-3);
        feed(node, calls);
        node.advance(1e-3);
        const frame = i === 0 ? 1 : i === c.exchanges - 1 ? 2 : 0;
        if (frame === 0) continue;
        const files = node.tireOutput();
        assert.equal(files.meshInfo, c.files.K0);
        sameText(files.meshState, c.files[`L${frame}`], FILES[0]);
        sameText(files.terrainForce, c.files[`V${frame}`], FILES[1]);
        results += files.results;
    }
    sameText(results, c.files.K1, FILES[2]);
    sameText(node.tireText().lowestNode, c.files.K2, 0);
    // PrintContactData of the last terrain forces, as the terrain force file lists them.
    const listed = node.tireText().contactData.trim().split("\n").slice(1).map(l => l.match(/id = (\d+)/)[1]);
    assert.deepEqual(listed, c.files.V2.trim().split("\n").slice(5).map(l => l.trim().split(/\s+/)[0]));
    const { call, pose, velocity, force, other } = node.errors();
    assert.equal(call, undefined);
    assert.deepEqual([pose, velocity], [0, 0]);
    console.log(`case ${k}: force ${force.toExponential(1)}, other ${other.toExponential(1)}, ${(node.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
    assert.ok(force <= BOUNDS[k][0] && other <= BOUNDS[k][1], `case ${k}: ${force} ${other}`);
    assert.ok(node.memoryBytes() < 96 * 2 ** 20);
}

// Rejections: a file of another tire, bad settings, another rank, a late set-up.
const c = cases[2];
await assert.rejects(open(c, { spec: "{}" }));
await assert.rejects(open(c, { spec: `${c.spec}${" ".repeat(2 ** 16)}` }));
for (const stepSize of [0, NaN, -1, 0.99e-8]) await assert.rejects(open(c, { stepSize }));
await assert.rejects(open(c, { pressure: 1 }));
await assert.rejects(createCosimReplay(wasm, c.rows.join("\n"), 1, { flexibleTire: { spec: c.spec } }));
await assert.rejects(createCosimReplay(wasm, c.rows.join("\n"), 2, { bypassTire: [1, 1, 1], flexibleTire: { spec: c.spec } }));

// The largest tire that WebAssembly takes, 512 elements with 1792 layers, steps within 96 MiB; the next one is refused.
const divisions = n => ({ spec: c.spec.replace(/("Number Elements Circumference" *: *)\d+/, `$1${n}`), stepSize: 1e-3 });
const largest = await open(c, divisions(64));
const answers = c.rows.map(r => r.split(","));
largest.initialize();
feed(largest, answers);
largest.synchronize(0, 0);
feed(largest, answers);
largest.advance(1e-3);
console.log(`512 elements: ${(largest.memoryBytes() / 2 ** 20).toFixed(1)} MiB`); // 73.3 MiB
assert.ok(largest.memoryBytes() < 96 * 2 ** 20);
const larger = await open(c, divisions(65));
larger.initialize();
assert.throws(() => feed(larger, c.rows.map(r => r.split(","))));

const early = await open(c);
assert.throws(() => early.tireOutput());
assert.throws(() => early.tireText());


// ChDeformableTire ASCII files hold just the mesh. Restore into the
// initialized node and verify that a rejected read cannot mutate it.
for (const [k, c] of cases.entries()) {
    const node = await open(c, { pressure: k !== 4 });
    const calls = c.rows.map(r => r.split(","));
    node.initialize();
    feed(node, calls);
    const initial = node.writeTireCheckpoint();
    const start = node.tireOutput().meshState;
    assert.ok(initial.startsWith("COMPONENT\n"));
    assert.equal(initial.split("\n")[3], "1 0");
    node.synchronize(0, 0);
    feed(node, calls);
    node.advance(1e-3);
    const saved = node.writeTireCheckpoint();
    const stepped = node.tireOutput().meshState;
    assert.notEqual(saved, initial);
    for (const bad of [saved.slice(0, -1), saved + "extra\n", saved.replace("COMPONENT", "SYSTEM"),
        saved.replace("\n1 0\n", "\n")]) {
        assert.equal(node.readTireCheckpoint(bad), false);
        assert.equal(node.writeTireCheckpoint(), saved);
    }
    assert.ok(node.readTireCheckpoint(initial));
    assert.equal(node.tireOutput().meshState, start);
    // Optional C++ cross-read. Use the original JSON and an independent wheel.
    if (process.argv[3] === "--exchange") {
        const [, , , , exchange, root, dir] = process.argv;
        const base = dir + "/case-" + k;
        writeFileSync(base + ".json", c.spec);
        writeFileSync(base + ".wasm", saved);
        execFileSync(exchange, [root, String(k), base + ".json", base + ".wasm", base + ".cpp"]);
        assert.ok(node.readTireCheckpoint(readFileSync(base + ".cpp", "utf8")));
        sameText(node.tireOutput().meshState, stepped, FILES[0]);
        assert.ok(node.readTireCheckpoint(initial));
    }
    assert.ok(node.readTireCheckpoint(saved));
    assert.equal(node.tireOutput().meshState, stepped);
}
console.log("vehicle_cosim_flexible_tire: ok");
