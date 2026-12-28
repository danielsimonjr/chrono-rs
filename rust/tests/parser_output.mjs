// ChParserYAML, the base of the YAML parsers, through Wasm against the compiled class
// (parser-output.csv, made by src/tests/rust/parser-output.sh): the twin of parser_output.rs.
// Tolerance, declared before the comparison: text, flags, counts and settings are equal; the frame
// acceleration (m/s^2) and its direction are equal to 1e-15.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createOutput, createYamlParser } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const cases = new Map();
for (const line of (await readFile(new URL("parser-output.csv", import.meta.url), "utf8")).trimEnd().split("\n")) {
    const [name, key, value] = line.split(",");
    if (!cases.has(name)) cases.set(name, new Map());
    assert.ok(!cases.get(name).has(key));
    cases.get(name).set(key, value.replaceAll("\\n", "\n").replaceAll("\\c", ","));
}
const near = (a, b) => assert.ok(Math.abs(a - b) <= 1e-15, `${a} against ${b}`);

function checkSettings(rows, at, parser) {
    const s = parser.settings();
    const text = key => rows.get(at + key), num = key => Number(text(key)), flag = key => text(key) === "1";
    const vec = key => ["x", "y", "z"].map(a => num(`${key}.${a}`));
    assert.equal(s.output.enabled, flag("OutputEnabled"));
    assert.equal(s.output.format.toUpperCase(), text("GetOutputFormat"));
    assert.equal(s.output.mode.toUpperCase(), text("GetOutputMode"));
    assert.equal(s.output.fps, num("GetOutputFPS"));
    assert.equal(s.visual.enabled, flag("VisualizationEnabled"));
    assert.equal(s.visual.renderFps, num("GetRenderFPS"));
    assert.equal(s.visual.cameraVertical, text("GetCameraVerticalDir"));
    assert.deepEqual(s.visual.cameraLocation, vec("GetCameraLocation"));
    assert.deepEqual(s.visual.cameraTarget, vec("GetCameraTarget"));
    assert.equal(s.visual.enableShadows, flag("EnableShadows"));
    assert.equal(s.visual.writeImages, flag("WriteImages"));
    assert.equal(s.imageDir, text("GetImageDir"));
    assert.equal(s.name, text("GetName"));
    assert.equal(s.outputDir, text("output_dir"));
    // What ReadFrameAcceleration kept.
    vec("GetFrameAccelerationDirection").forEach((x, i) => near(s.frameAccelerationDirection[i], x));
    assert.equal(s.hasFrameAcceleration, flag("GetFrameAcceleration"));
    for (const t of [0, 0.3, 1.25]) {
        if (s.hasFrameAcceleration) near(parser.frameAcceleration(t), num(`GetFrameAcceleration(${t.toFixed(6)})`));
        else assert.equal(parser.frameAcceleration(t), null);
    }
}

function checkFrames(rows, at, parser) {
    let i = 0;
    for (; rows.has(`${at}${i}.time`); i++) {
        const get = key => rows.get(`${at}${i}.${key}`);
        const time = Number(get("time"));
        assert.equal(String(parser.output(time) ?? -1), get("Output"), `${at}${i}`);
        const { run, draw, image } = parser.render(time, i !== 9);
        assert.deepEqual([String(+run), String(+draw), image ?? ""], [get("Render"), get("rendered"), get("image")], `${at}${i}`);
    }
    return i;
}

let calls = 0;
assert.equal(cases.size, 6);
for (const [name, rows] of cases) {
    const parser = await createYamlParser(source, rows.get("yaml"), name, { compiledQuirks: true });
    if (name === "default") checkSettings(rows, "", parser);
    checkSettings(rows, "loaded.", parser);
    assert.equal(parser.setOutputDir(".").text, rows.get("quiet.SetOutputDir"));
    checkSettings(rows, "quiet.", parser);
    parser.setVerbose(true);
    const before = parser.settings();
    assert.equal(before.verbose, true);
    const theirs = rows.get("missing.SetOutputDir");
    if (theirs.startsWith("error: ")) {
        assert.throws(() => parser.setOutputDir("no/such", false), new RegExp(theirs.slice(7)));
        assert.deepEqual(parser.settings(), before);
    } else {
        assert.equal(parser.setOutputDir("no/such", false).text, theirs);
    }
    const { text, create } = parser.setOutputDir("run");
    assert.equal(text, rows.get("SetOutputDir"));
    assert.equal(create, rows.get("images") === "1" ? "run/images" : null);
    checkSettings(rows, "set.", parser);
    assert.equal(parser.printOutputFileInfo(), rows.get("PrintOutputFileInfo"));
    assert.equal(parser.printOutputFileName("Files of part 2: ", "part_2"), rows.get("PrintOutputFileName"));
    assert.equal(parser.outputFile(), null);
    calls += checkFrames(rows, "frame.", parser);
    assert.equal(parser.outputFile()?.name ?? "", rows.get("WriteOutput"));
    // The second parser uses independent counters.
    const second = await createYamlParser(source, rows.get("yaml"), name, { compiledQuirks: true });
    calls += checkFrames(rows, "second.", second);
}
assert.equal(calls, 6 * 2 * 14);

// By default each parser keeps its own frequency.
const yaml = "output:\n  format: ASCII\n  fps: 10\n";
const first = await createYamlParser(source, yaml), second = await createYamlParser(source, yaml);
for (const [i, t] of [0, 0.1, 0.2].entries()) assert.equal(first.output(t), i);
assert.equal(first.output(0), null);
assert.equal(second.output(0), 0);
assert.throws(() => second.setFrames({ output: -1, render: 0 }));
assert.deepEqual(second.settings().frames, { output: 1, render: 0 });

// Interleaved renderers, including a closed window, have separate image counters.
const loadScreen = (fps, extension) => createYamlParser(source,
    `output:\n  format: ASCII\n  fps: ${fps}\nvisualization:\n  render_fps: ${fps}\n  output:\n    save_images: true\n    image_type: ${extension}\n`);
const left = await loadScreen(10, "png"), right = await loadScreen(20, "bmp");
left.setOutputDir("a");
right.setOutputDir("b");
assert.equal(left.output(0), 0);
assert.equal(left.render(0).image, "a/images/img_00001.png");
assert.deepEqual(right.render(0, false), { run: false, draw: false, image: null });
assert.deepEqual(right.settings().frames, { output: 0, render: 0 });
assert.equal(right.output(0), 0);
assert.equal(right.render(0).image, "b/images/img_00001.bmp");
assert.equal(left.output(0.05), null);
assert.equal(left.render(0.05).draw, false);
assert.equal(right.output(0.05), 1);
assert.equal(right.render(0.05).image, "b/images/img_00002.bmp");
assert.equal(left.output(0.1), 1);
assert.equal(left.render(0.1).image, "a/images/img_00002.png");
left.setFrames({ output: 0, render: 0 });
assert.equal(left.output(0), 0);

// Images go to the documented images subdirectory; the compiled class forgets it.
for (const [compiledQuirks, dir] of [[false, "./images"], [true, "."]]) {
    const parser = await createYamlParser(source, "visualization:\n  output:\n    save_images: true\n", "a", { compiledQuirks });
    assert.equal(parser.settings().imageDir, dir);
    assert.deepEqual(parser.render(0), { run: true, draw: true, image: `${dir}/img_00001.bmp` });
    assert.equal((await createYamlParser(source, "name: b\n", "a", { compiledQuirks })).settings().imageDir, "./images");
}

// writeOutput opens the file that an empty ChOutput of the settings writes.
for (const format of ["ascii", "hdf5"]) {
    const parser = await createYamlParser(source, `name: m\noutput:\n  format: ${format}\n  mode: SERIES\n`);
    assert.equal(parser.writeOutput(), true);
    const { name, bytes } = parser.outputFile();
    assert.equal(name, `./m.SERIES.${format === "ascii" ? "txt" : "h5"}`);
    const empty = (await createOutput(source, { format, mode: "series" })).finish();
    assert.deepEqual(bytes, format === "ascii" ? new TextEncoder().encode(empty) : empty);
}
const none = await createYamlParser(source);
assert.equal(none.output(0), null);
assert.equal(none.writeOutput(), false);
assert.equal(none.outputFile(), null);

// Malformed and oversized input is refused; the parser keeps its state.
for (const text of ["output: [", "output:\n  mode: SERIES\n", "output:\n  format: ASCII\n  fps: fast\n",
    "visualization:\n  camera:\n    vertical: x\n", "simulation:\n  frame_acceleration:\n    direction: [1, 0, 0]\n",
    "simulation:\n  frame_acceleration:\n    direction: [0, 0, 0]\n    function:\n      type: CONSTANT\n      value: 1\n",
    "a\0b"]) {
    await assert.rejects(createYamlParser(source, text), RangeError);
}
await assert.rejects(createYamlParser(source, " ".repeat(1024 * 1024 + 1)), RangeError);
// The largest text: 1 MiB in 32768 lines, the most that a document has; the memory of the instance that holds it.
const { instantiate } = WebAssembly;
let memory;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    memory = instance.exports.memory;
    return instance;
};
const largest = ["name: big", ...Array.from({ length: 32767 }, (_, i) => `k${i}: 1`)].map(l => `${l.padEnd(31)}\n`).join("");
assert.equal(largest.length, 1024 * 1024);
const big = await createYamlParser(source, largest);
WebAssembly.instantiate = instantiate;
assert.equal(big.settings().name, "big");
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `${memory.buffer.byteLength}`);
await assert.rejects(createYamlParser(source, `${largest} `), RangeError);
await assert.rejects(createYamlParser(source, `name: big\n${"k: 1\n".repeat(32768)}`), RangeError);
// A time far away gives one frame, not all that were missed.
const far = await createYamlParser(source, "output:\n  format: ASCII\n  mode: SERIES\n  fps: 100\n");
assert.deepEqual([far.output(1e300), far.settings().frames.output], [0, 1]);
assert.equal(far.render(1e300).draw, true);
none.setOutputDir("d".repeat(4096));
const kept = none.settings();
assert.throws(() => none.setOutputDir("d".repeat(4097)), RangeError);
assert.throws(() => none.output(NaN), RangeError);
assert.throws(() => none.render(NaN), RangeError);
assert.deepEqual(none.settings(), kept);

console.log(`parser_output: ${cases.size} cases, ${calls} calls of Output and Render, memory ${memory.buffer.byteLength} bytes`);
