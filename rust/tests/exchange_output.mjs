// Compare the Wasm ChOutputASCII text with the C++ files, from the same 17-digit program.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { writeOutputAscii } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const program = await fixture("exchange-output-program.csv");

assert.equal(await writeOutputAscii(module, program, "FRAMES"), await fixture("exchange-output-frames.txt"));
assert.equal(await writeOutputAscii(module, program), await fixture("exchange-output-frames.txt"));
assert.equal(await writeOutputAscii(module, program, "SERIES"), await fixture("exchange-output-series.txt"));

// Rejections: unknown mode, malformed rows and a series frame with more bodies than the first.
const first = program.slice(0, program.indexOf("write,"));
const body = first.split("\n").find(l => l.startsWith("body"));
const grown = `${first}write,0,0\n${first}${body}\nwrite,1,1\n`;
assert.ok((await writeOutputAscii(module, grown, "FRAMES")).length > 0);
for (const [text, mode] of [[program, "frames"], ["assembly\nshaft,1,s,0\nwrite,0,0\n", "FRAMES"],
    ["", "FRAMES"], [grown, "SERIES"]]) {
    await assert.rejects(() => writeOutputAscii(module, text, mode));
}
console.log("exchange_output: frames and series text equal to C++");
