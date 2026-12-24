// Memory bounds of the post-processing and FMI exports of this port: for each export one call
// with the largest accepted input keeps the Wasm memory below 96 MiB, and one byte or one line
// more is refused. Each check runs in a fresh instance and reads memory.buffer.byteLength.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const LIMIT = 96 * 1024 * 1024;
const encoder = new TextEncoder();
function run(name, text) {
    const raw = new WebAssembly.Instance(module, {}).exports;
    const bytes = encoder.encode(text);
    const ptr = raw.input_buffer(bytes.length);
    assert.notEqual(ptr, 0);
    new Uint8Array(raw.memory.buffer, ptr, bytes.length).set(bytes);
    const size = raw[name]();
    if (process.env.DEBUG_MEMORY && size < 0) console.log(new TextDecoder().decode(new Uint8Array(raw.memory.buffer, raw.diagnostic_buffer() >>> 0, -size)));
    assert.ok(raw.memory.buffer.byteLength < LIMIT, `${name}: ${raw.memory.buffer.byteLength}`);
    return size;
}
// `count` copies of `line` and a first line `start + filler + end` that brings the text to `bytes`.
function exact(start, end, line, tail, bytes) {
    const body = line.repeat(Math.floor((bytes - tail.length - start.length - end.length - 1) / line.length)) + tail;
    const filler = bytes - body.length - start.length - end.length;
    assert.ok(filler > 0);
    return start + "0".repeat(filler) + end + body;
}
// ChPovRay program: 4 MiB of settings lines and a script.
{
    const MAX = 4 << 20;
    const text = exact("set,ambient,0.5,0.5,", "0.5\n", "set,ambient,0.5,0.5,0.5\n", "script\n", MAX);
    assert.equal(text.length, MAX);
    assert.ok(run("exchange_povray", text) > 0);
    assert.equal(run("exchange_povray", `${text} `), 0);
}
// ChGnuPlot program: 100000 lines (the last one a long command), the script below 16 MiB.
{
    const lines = Array.from({ length: 99999 }, (_, i) => `command\tset label ${i} "${"x".repeat(100)}"`);
    const text = lines.join("\n") + "\nplot_file\tdata.dat\t1\t2\tdata\twith lines\n";
    assert.ok(run("exchange_gnuplot", text) > 0);
    assert.ok(run("exchange_gnuplot_run", text) > 0);
    const more = `command\tset grid\n${text}`;
    assert.equal(run("exchange_gnuplot", more), 0);
    assert.equal(run("exchange_gnuplot_run", more), 0);
}
// File naming program of ChPovRay: 1 MiB of frame lines and a script.
{
    const MAX = 1 << 20;
    const text = exact("class,povray\nset,base_path,b", "\n", "set,frame,1\n", "script\n", MAX);
    assert.equal(text.length, MAX);
    assert.ok(run("exchange_postprocess_names", text) > 0);
    assert.equal(run("exchange_postprocess_names", `${text}x`), 0);
}
// FmuChronoComponentBase exporter: 10000 variables (time and 9999 more) in a 4 MiB program.
{
    const MAX = 4 << 20;
    const head = "exporter\t2\tmodel\ttoken\t1\t0\t0";
    const pad = Math.floor((MAX - head.length) / 10000) - 60;
    const rows = Array.from({ length: 9999 }, (_, i) =>
        `add\tv${String(i).padStart(5, "0")}\treal\t1\tm\t${"d".repeat(pad)}\tparameter\tfixed\t`);
    let text = [head, ...rows].join("\n");
    const size = encoder.encode(text).length;
    assert.ok(size <= MAX, `${size}`);
    const padded = text.replace("\tm\td", `\tm\t${"d".repeat(MAX - size)}d`);
    assert.equal(encoder.encode(padded).length, MAX);
    assert.ok(run("fmi_export_rows", padded) > 0);
    assert.ok(run("fmi_export_rows", `${padded}d`) < 0);
    // One variable more than the exporter takes is refused too.
    assert.ok(run("fmi_export_rows", `${text}\nadd\tw\treal\t1\tm\td\tparameter\tfixed\t`) < 0);
}
console.log("post-processing and FMI export memory checks passed");
