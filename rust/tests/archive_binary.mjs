// Replay standalone ChArchiveOutBinary values through Wasm. The streams are little endian
// with a 64-bit size_t. The generator can pass a fresh C++ fixture directory and a directory
// for an independent C++ reload.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import {
    loadMathArchive, readMathArchiveBinary, writeMathArchiveBinary,
} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const where = name => input ? join(input, name) : new URL(name, import.meta.url);
const csv = await readFile(where(input ? "cpp.csv" : "archive-binary.csv"), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const KINDS = ["vector", "quaternion", "frame", "movingFrame", "vector2", "coordsys"];

for (const [i, row] of rows.entries()) {
    const path = `archive-binary-${i}.bin`;
    const bytes = Uint8Array.from(await readFile(where(path)));
    const text = await readFile(new URL(`archive-math-${i}.json`, import.meta.url), "utf8");
    const reference = await loadMathArchive(module, text);
    const kind = KINDS[row[1]];
    assert.equal(reference.kind, kind);
    const json = await readMathArchiveBinary(module, reference.name, kind, bytes);
    assert.deepEqual(await loadMathArchive(module, json), reference);
    // The encoder reproduces the C++ stream byte for byte, for both widths of unsigned long.
    for (const longBytes of [4, 8]) {
        assert.deepEqual(await writeMathArchiveBinary(module, json, { longBytes }), bytes);
    }
    if (output) await writeFile(join(output, path), await writeMathArchiveBinary(module, json));
}

// Damaged streams are rejected as a whole.
const bytes = Uint8Array.from(await readFile(new URL("archive-binary-7.bin", import.meta.url)));
const read = (data, kind = "movingFrame") => readMathArchiveBinary(module, "motion", kind, data);
for (const end of [1, 4, 5, bytes.length >> 1, bytes.length - 1]) {
    await assert.rejects(read(bytes.slice(0, end)), RangeError);
}
await assert.rejects(read(Uint8Array.of(...bytes, 0)), RangeError);
for (const kind of ["vector", "quaternion", "frame", "coordsys", "vector2"]) {
    await assert.rejects(read(bytes, kind), RangeError);
}
const nan = bytes.slice();
new DataView(nan.buffer).setFloat64(nan.length - 8, NaN, true);
await assert.rejects(read(nan), RangeError);
await assert.rejects(readMathArchiveBinary(module, "motion", "movingFrame", bytes, { longBytes: 3 }), RangeError);
console.log("archive-binary: 12 values, byte-identical, largest difference 0");
