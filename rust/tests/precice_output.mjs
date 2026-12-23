// Replay of precice-output.csv (src/tests/rust/precice-output.sh) through Wasm: the terminal
// messages of the verbose ChPreciceAdapter, its output frames and the ASCII output file.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceOutput } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const file = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const csv = await readFile(new URL("precice-output.csv", import.meta.url), "utf8");
const numbers = new Map(), texts = new Map();
for (const line of csv.trim().split("\n")) {
    const [c, code] = line.split(",", 2).map(Number);
    const second = line.indexOf(",", line.indexOf(",") + 1);
    const rest = second < 0 ? "" : line.slice(second + 1);
    const key = `${c},${code}`;
    if (code === 50 || code === 51) {
        if (!texts.has(key)) texts.set(key, []);
        texts.get(key).push(Buffer.from(rest, "hex").toString("utf8"));
    } else {
        if (!numbers.has(c)) numbers.set(c, []);
        numbers.get(c).push([code, ...(code === 99 ? [] : rest.split(",").filter(Boolean).map(Number))]);
    }
}

const solid = { participant: "Solid", step: 0.04, window: 0.1, end: 0.3, initialData: true };
const cases = [
    ["serial.xml", solid],
    ["implicit.xml", { ...solid, yaml: await file("solid.yaml"), step: 0.05, end: 0.2, iterations: 3,
        initialData: false, mode: "SERIES", fps: 50 }],
    ["added-mass.xml", { ...solid, bodies: 2, step: 0.1, end: 0.2, initialData: false, format: "NONE" }],
    ["added-mass.xml", { ...solid, participant: "Fluid", bodies: 1, step: 1, end: 0.2, output: false, visualize: true }],
    ["serial.xml", { ...solid, participant: "Ghost", initialData: false }],
    ["serial.xml", solid],
];

const xml = await file("serial.xml");
// Times, states and data are short sums of the same terms (below 3000).
const TOL = 1e-12;
let worst = 0, lines = 0;
const instance = await WebAssembly.instantiate(wasm, {});
for (const [id, [xml, options]] of cases.entries()) {
    const run = await tracePreciceOutput(instance, { xml: await file(xml), fileName: `rust/tests/precice/${xml}`,
        compiledQuirks: true, ...options });
    const rows = run.error === null ? run.rows : [...run.rows, [99]];
    const expected = numbers.get(id);
    assert.equal(rows.length, expected.length, `case ${id} rows`);
    rows.forEach((r, k) => {
        assert.equal(r.length, expected[k].length, `case ${id} row ${k}`);
        r.forEach((v, i) => {
            const e = Math.abs(v - expected[k][i]) / Math.max(1, Math.abs(expected[k][i]));
            worst = Math.max(worst, e);
            assert.ok(e <= TOL, `case ${id} row ${k}: ${r} vs ${expected[k]}`);
        });
    });
    assert.deepEqual(run.messages, texts.get(`${id},50`) ?? [], `case ${id} messages`);
    const out = new TextDecoder().decode(run.file);
    assert.deepEqual(out ? out.split("\n").slice(0, -1) : [], texts.get(`${id},51`) ?? [], `case ${id} file`);
    lines += run.messages.length;
}

// The adapter after initialization (case 0): the getters of ChPreciceAdapter, against the
// "Register mesh" and "Coupling meshes and data" messages of the reference.
{
    const run = await tracePreciceOutput(wasm, { xml: await file("serial.xml"), ...solid });
    const a = run.adapter;
    assert.equal(a.participantName, "Solid");
    assert.equal(a.modelName, "");
    assert.equal(a.readTime, "WINDOW_START");
    assert.equal(a.maxTimeStepSize, 0.1);
    assert.equal(a.ongoing, true);
    assert.equal(a.windowComplete, false);
    assert.deepEqual([a.verbose, a.output, a.visualize, a.useDegrees], [true, true, false, true]);
    assert.deepEqual(a.outputSettings, { format: "ASCII", mode: "FRAMES", fps: 20 });
    assert.equal(a.outputDir, ".");
    assert.equal(a.dataRoot, ".");
    assert.deepEqual(a.configuration.summary, texts.get("0,50").slice(1, 11));
    assert.deepEqual([a.configuration.addedMass, a.configuration.dynamicAddedMass], [false, false]);
    assert.deepEqual(a.configuration.schemes, [{ type: "serial-explicit", serial: true, first: "Fluid", second: "Solid",
        participants: ["Fluid", "Solid"] }]);
    assert.deepEqual(a.meshes.map(m => m.name), ["SolidMesh", "SolidPlane"]);
    const reg = texts.get("0,50");
    for (const m of a.meshes) {
        const at = reg.indexOf(`[Solid] Register mesh '${m.name}'`);
        assert.equal(reg[at + 1].trim(), `dimension:        ${m.dimensions}`);
        assert.equal(reg[at + 2].trim(), `num. vertices:    ${m.vertices}`);
        assert.equal(reg[at + 3].trim(), `mesh type:        ${m.typeName}`);
        const list = d => d.filter(x => x.used).map(x => `'${x.name}' (${x.dimensions},${x.typeName})  `).join("");
        assert.equal(reg[at + 4], `        read interfaces:  ${list(m.read)}`);
        assert.equal(reg[at + 5], `        write interfaces: ${list(m.write)}`);
    }
    assert.deepEqual(a.meshes.map(m => m.type), [2, 3]);
    assert.deepEqual(a.meshes[1].write, [{ name: "Flux", dimensions: 1, type: 0, typeName: "GENERIC", used: false }]);
    const yaml = await tracePreciceOutput(wasm, { xml: await file("implicit.xml"), ...cases[1][1] });
    assert.equal(yaml.adapter.meshes[0].read[0].typeName, "FORCES");
    assert.equal(yaml.adapter.useDegrees, false, "solid.yaml sets angle_degrees: false");
    // SetModelName, SetOutputDir and SetVisualizationSettings: the render schedule at 10 Hz
    // before each step and the image directory <output dir>/images.
    const vis = await tracePreciceOutput(wasm, { xml, ...solid, modelName: "flap", outputDir: "out", visualize: true,
        visualization: { renderFps: 10, cameraVertical: "Y", cameraLocation: [0, 0, 3], writeImages: true } });
    assert.equal(vis.error, null);
    assert.deepEqual([vis.adapter.modelName, vis.adapter.outputDir, vis.adapter.imageDir, vis.adapter.configFile],
        ["flap", "out", "out/images", "precice.xml"]);
    const renders = vis.rows.filter(r => r[0] === 42);
    assert.deepEqual(renders[0], [42, 0, 0]);
    renders.forEach((r, k) => assert.ok(r[1] === k && r[2] >= k / 10 - 1e-12, `${r}`));
    assert.equal(renders.length, 3);
    const novis = await tracePreciceOutput(wasm, { xml, ...solid, visualize: true });
    assert.equal(novis.adapter.visualize, false, "no rendering turns visualization off");
    assert.notEqual((await tracePreciceOutput(wasm, { xml, ...solid, visualization: { renderFps: 0 } })).error, null);
    await assert.rejects(tracePreciceOutput(wasm, { xml, ...solid, visualization: { cameraVertical: "X" } }), RangeError);
    assert.equal((await tracePreciceOutput(wasm, { xml, ...solid, participant: "Ghost" })).adapter, null);
}

// Documented: every adapter counts its own frames, so a second run writes the frames again.
const frames = r => r.rows.filter(x => x[0] === 40);
const first = await tracePreciceOutput(wasm, { xml: await file("serial.xml"), ...solid });
const again = await tracePreciceOutput(wasm, { xml: await file("serial.xml"), ...solid });
assert.deepEqual(frames(first), numbers.get(0).filter(x => x[0] === 40));
assert.deepEqual(frames(again), frames(first));
const count = (r, end) => r.messages.filter(m => m.endsWith(end)).length;
assert.equal(count(first, "] Write data"), count(first, "Prepare write data"));

// Rejections: settings, sizes and text.
for (const bad of [{ fps: 0 }, { fps: NaN }, { format: "XML" }, { mode: "ALL" }, { output: 1 },
    { fileName: "a\0b" }, { bodies: 5 }, { end: 2001 * 0.1, window: 0.1, step: 0.1 }]) {
    await assert.rejects(tracePreciceOutput(wasm, { xml, ...solid, ...bad }), RangeError, JSON.stringify(bad));
}
// The largest accepted run (2000 passes) stays below 96 MiB; a path above 4096 bytes is refused.
const big = await WebAssembly.instantiate(wasm, {});
const long = await tracePreciceOutput(big, { xml, ...solid, window: 0.1, step: 0.1, end: 2000 * 0.1, fps: 1000 });
assert.equal(long.error, null);
assert.ok(big.exports.memory.buffer.byteLength < 96 * 2 ** 20, `${big.exports.memory.buffer.byteLength}`);
const path = await tracePreciceOutput(wasm, { xml, ...solid, fileName: "p".repeat(4097) });
assert.ok(path.error !== null && path.messages.length === 0);
assert.equal((await tracePreciceOutput(wasm, { xml, ...solid, fileName: "p".repeat(4096) })).error, null);

// The raw export refuses what the wrapper checks too: flags, format, mode, camera, bodies,
// passes and the number of text parts.
{
    const raw = (await WebAssembly.instantiate(wasm, {})).exports;
    const put = parts => {
        const data = new TextEncoder().encode(parts.join("\0"));
        const at = raw.input_buffer(data.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, data.length).set(data);
    };
    const parts = [xml, "", "Solid", "f.xml", "", "", "", ""];
    const call = (o = {}) => {
        const a = { window: 0.1, end: 0.3, iterations: 1, step: 0.04, bodies: 0, flags: 1, format: 1, mode: 0, fps: 20,
            camera: 0, ...o };
        put(o.parts ?? parts);
        return raw.precice_output_trace(a.window, a.end, a.iterations, a.step, a.bodies, a.flags, a.format, a.mode,
            a.fps, 10, a.camera, 0, 0, 1, 0, 0, 0);
    };
    assert.ok(call() > 0);
    for (const bad of [{ flags: 128 }, { format: 3 }, { mode: 2 }, { camera: 2 }, { bodies: 5 },
        { window: 0.1, step: 0.1, end: 2001 * 0.1 }, { parts: parts.slice(1) }, { parts: [...parts, ""] }]) {
        assert.equal(call(bad), 0, JSON.stringify(Object.keys(bad)));
    }
    assert.ok(call({ window: 0.1, step: 0.1, end: 2000 * 0.1 }) > 0);
    put(["3\n1 2 3\n4 5 6\n7 8 9\n"]);
    assert.equal(raw.precice_points(3, 0), 9);
    assert.equal(raw.precice_points(1, 0), -1);
    assert.equal(raw.precice_points(3, 2), -1);
}

console.log(`precice_output: ${cases.length} cases, ${lines} terminal lines, largest relative error ${worst.toExponential(2)}`);
