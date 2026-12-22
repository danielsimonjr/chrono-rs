// Replay rust/tests/exchange-output-program.csv, the 17-digit state that the real
// ChOutputASCII wrote in three frames (src/tests/rust/exchange-output.sh), through the
// Wasm ChOutputASCII of createOutput, as exchange_output.rs does natively. The FRAMES
// and SERIES text must equal the C++ files byte for byte (tolerance 0). The row layout
// is described in exchange_output.rs; an `unsupported` node is left out, as C++ skips it.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createOutput } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const program = await fixture("exchange-output-program.csv");
const framesTxt = await fixture("exchange-output-frames.txt");
const seriesTxt = await fixture("exchange-output-series.txt");
assert.equal(program.trim().split("\n").length, 75);

function parse(text) {
    const writes = [];
    let sets = [], channels = [];
    for (const line of text.trim().split("\n")) {
        const f = line.split(","), kind = f[0];
        const num = i => f.slice(i).map(Number);
        if (kind === "assembly") { sets.push({}); continue; }
        if (kind === "channel") { channels.push({ name: f[1], units: f[2], value: Number(f[3]) }); continue; }
        if (kind === "write") {
            writes.push({ frame: Number(f[1]), time: Number(f[2]), sets, channels });
            sets = []; channels = [];
            continue;
        }
        const c = sets.at(-1), id = Number(f[1]), name = f[2];
        const push = (key, item) => (c[key] ??= []).push(item);
        switch (kind) {
            case "body": { const a = num(3); push("bodies", { id, name, com: a.slice(0, 19), ref: a.slice(19) }); break; }
            case "shaft": push("shafts", { id, name, values: num(3) }); break;
            case "joint": { const a = num(3); push("joints", { id, name, values: a.slice(0, 12), violations: a.slice(12) }); break; }
            case "couple": push("couples", { id, name, shafts: [f[3], f[4]], values: num(5) }); break;
            case "bushing": push("bushings", { id, name, values: num(3) }); break;
            case "tsda": push("tsdas", { id, name, values: num(3) }); break;
            case "rsda": push("rsdas", { id, name, values: num(3) }); break;
            case "lin_motor": push("linMotors", { id, name, values: num(3) }); break;
            case "rot_motor": push("rotMotors", { id, name, values: num(3) }); break;
            case "mesh": push("meshNodes", { mesh: name || `mesh_${id}`, nodes: [] }); break;
            case "node": {
                const a = num(3), node = { id, values: a.slice(0, 6) };
                if (name === "unsupported") { assert.equal(a.length, 0); break; }
                if (name === "xyzd") node.slope = a.slice(6, 9);
                else if (name === "xyzrot") node.rot = a.slice(6, 13);
                else assert.equal(name, "xyz");
                c.meshNodes.at(-1).nodes.push(node);
                break;
            }
            default: assert.fail(`row ${kind}`);
        }
    }
    return writes;
}

async function run(mode, writes) {
    const out = await createOutput(module, { format: "ascii", mode });
    for (const w of writes) {
        if (!out.write(w.frame, w.time, w.sets, w.channels)) return null;
    }
    return out.finish();
}

const writes = parse(program);
assert.equal(writes.length, 3);
// The program holds -0, which JSON.stringify would print as 0.
assert.ok(writes[0].sets[0].joints[0].values.slice(0, 3).every(x => Object.is(x, -0)));
const frames = await run("frames", writes);
assert.equal(frames, framesTxt);
assert.ok(frames.includes(" -0 ") && frames.includes("'mesh_19'"));
assert.equal(await run("series", writes), seriesTxt);

// A frame with one more body is written in FRAMES mode and refused in SERIES mode, with
// the buffers unchanged.
const grown = structuredClone(writes);
grown[1].sets[0].bodies.push(grown[0].sets[0].bodies[0]);
assert.ok((await run("frames", grown)).length > framesTxt.length);
assert.equal(await run("series", grown), null);
const series = await createOutput(module, { format: "ascii", mode: "series" });
assert.equal(series.write(0, 0, writes[0].sets, writes[0].channels), true);
const before = series.finish();
assert.equal(series.write(1, 1, grown[1].sets, grown[1].channels), false);
assert.equal(series.write(1, 1, writes[0].sets, []), false);
assert.equal(series.finish(), before);

// Empty writers.
assert.equal((await createOutput(module, { format: "ascii", mode: "frames" })).finish(), "");
assert.equal((await createOutput(module, { format: "ascii", mode: "series" })).finish(),
    "Num time frames 0\nNum bodies:     0\nNum shafts:     0\nNum joints:     0\nNum TSDAs:      0\n" +
    "Num RSDAs:      0\nNum FEA nodes:  0\nNum channels:   0\nTime \n");
console.log("exchange_output: frames and series text equal to C++");
