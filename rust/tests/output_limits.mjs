// Limits of createOutput in Wasm, as output_limits.rs natively: for each, the largest
// accepted write and one above it, refused with the database unchanged, and the Wasm
// memory below 96 MiB after the writes and after finish.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createOutput } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const MiB = 1 << 20;
let peak = 0;
const small = () => {
    peak = Math.max(peak, memory.buffer.byteLength);
    assert.ok(memory.buffer.byteLength <= 96 * MiB, `${memory.buffer.byteLength / MiB} MiB`);
};
const channels = (n, prefix = "c") => Array.from({ length: n }, (_, i) => ({ name: `${prefix}${i}`, units: "", value: 0 }));
const joint = n => ({ joints: [{ id: 1, name: "j", values: Array(12).fill(0), violations: Array(n).fill(0) }] });

// A document of exactly 8 MiB is written; one byte more is refused before it is copied.
{
    const out = await createOutput(module, { format: "ascii", mode: "frames" });
    const doc = units => [{ name: "c", units, value: 0 }];
    const base = JSON.stringify({ frame: 0, time: 0, sets: [], channels: doc("") }).length;
    assert.equal(out.write(0, 0, [], doc("u".repeat(8 * MiB - base))), true);
    const before = out.finish();
    assert.equal(out.write(0, 0, [], doc("u".repeat(8 * MiB - base + 1))), false);
    assert.equal(out.finish(), before);
    small();
}

// 4095 bodies and their set, every number printed with 17 digits and an exponent (the
// widest JSON number), are written in each format and mode, and so is a mesh of 16000
// nodes: the document limits hold them.
{
    const w = -1.2345678901234567e-300;
    const frame = [w, w, w, 1, 0, 0, 0, ...Array(12).fill(w)];
    const bodies = Array.from({ length: 4095 }, (_, i) => ({ id: i, name: `b${i}`, com: frame, ref: frame }));
    for (const format of ["ascii", "hdf5"]) {
        for (const mode of ["frames", "series"]) {
            const out = await createOutput(module, { format, mode });
            assert.equal(out.write(0, 0, [{ bodies }]), true, `${format} ${mode}`);
            assert.equal(out.write(1, 1, [{ bodies }]), true, `${format} ${mode}`);
            small();
        }
    }
    const nodes = Array.from({ length: 16000 }, (_, id) => ({ id, values: [w, w, w, w, w, w] }));
    for (const format of ["ascii", "hdf5"]) {
        for (const mode of ["frames", "series"]) {
            const out = await createOutput(module, { format, mode });
            assert.equal(out.write(0, 0, [{ meshNodes: [{ mesh: "grid", nodes }] }]), true, `${format} ${mode}`);
            small();
        }
    }
}

// A document of 8 MiB of the densest JSON ("0,") is refused before it is parsed: the
// memory grows by less than twice the document.
{
    const out = await createOutput(module, { format: "ascii", mode: "frames" });
    const start = memory.buffer.byteLength;
    const n = (8 * MiB - 200) >> 1;
    assert.equal(out.write(0, 0, [joint(n)], []), false);
    assert.equal(out.finish(), "");
    assert.ok(memory.buffer.byteLength - start < 16 * MiB, `${(memory.buffer.byteLength - start) / MiB} MiB`);
    small();
}

// Sets, items and violations per write.
for (const format of ["ascii", "hdf5"]) {
    for (const mode of ["frames", "series"]) {
        const out = await createOutput(module, { format, mode });
        assert.equal(out.write(0, 0, [{}], channels(16383)), true);
        const before = out.finish();
        assert.equal(out.write(1, 0, [{}], channels(16384)), false);
        assert.equal(out.write(1, 0, Array(16385).fill({}), []), false);
        assert.equal(out.write(1, 0, [joint(65537)], channels(16382)), false);
        assert.deepEqual(out.finish(), before);
        small();
    }
}
{
    const out = await createOutput(module, { format: "ascii", mode: "frames" });
    assert.equal(out.write(0, 0, [joint(65536)], []), true);
    const before = out.finish();
    assert.equal(out.write(1, 0, [joint(65537)], []), false);
    assert.equal(out.finish(), before);
    // The largest parse: 1 MiB of numbers, refused for its violations.
    const n = (MiB - 200) >> 1;
    assert.equal(out.write(1, 0, [joint(n)], []), false);
    assert.equal(out.finish(), before);
    small();
}

// FRAMES text and HDF5 file up to 16 MiB: written until refused.
for (const [format, prefix] of [["ascii", "x".repeat(200)], ["hdf5", "channel_"]]) {
    const out = await createOutput(module, { format, mode: "frames" });
    const c = channels(4095, prefix.slice(0, format === "ascii" ? 200 : 8));
    let frame = 0;
    while (out.write(frame, 0, [], c)) frame++;
    small();
    const file = out.finish();
    assert.ok(file.length <= 16 * MiB && file.length > 4 * MiB, `${format} ${file.length} bytes in ${frame} frames`);
    assert.equal(out.write(frame, 0, [], c), false);
    assert.deepEqual(out.finish(), file);
    small();
}

// SERIES buffers of 2^20 numbers: 1024 records of 1023 channels and the time.
for (const format of ["ascii", "hdf5"]) {
    const out = await createOutput(module, { format, mode: "series" });
    const c = channels(1023);
    for (let i = 0; i < 1024; i++) assert.equal(out.write(0, i, [], c), true);
    small();
    assert.equal(out.write(0, 0, [], c), false);
    const file = out.finish();
    assert.ok(file.length > 0);
    small();
}
// The largest documents against a full database, then finish: the memory of every
// database, the 8 MiB document and the densest parse together stays below 96 MiB.
{
    const big = [{ name: "c", units: "u".repeat(8 * MiB - 200), value: 0 }];
    const dense = [joint((MiB - 200) >> 1)];
    for (const format of ["ascii", "hdf5"]) {
        for (const mode of ["frames", "series"]) {
            const out = await createOutput(module, { format, mode });
            const fill = mode === "series" ? channels(1023) : channels(4095, format === "ascii" ? "x".repeat(200) : "c");
            let frame = 0;
            while (out.write(frame, frame, [], fill)) frame++;
            assert.equal(out.write(frame, 0, [], big), false);
            assert.equal(out.write(frame, 0, dense, []), false);
            out.finish();
            out.finish();
            small();
        }
    }
}
console.log(`output_limits: every limit refused with the database unchanged, peak memory ${peak / MiB} MiB`);
