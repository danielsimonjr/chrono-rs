// Replays the Chrono::Vehicle unit fixtures of fmi-description.csv through Wasm:
// the description of each unit is written by fmiUnitDescription and read back by
// readModelDescription. The FMI 2 and FMI 3 probe fixtures build components
// through the Rust exporter API and are replayed natively (fmi_description.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { fmiUnitDescription, readModelDescription } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fmi-description.csv", import.meta.url), "utf8");

function fields(line) {
    const out = [""];
    let quoted = false;
    for (let i = 0; i < line.length; i++) {
        const ch = line[i];
        if (ch === '"' && quoted && line[i + 1] === '"') { out[out.length - 1] += '"'; i++; }
        else if (ch === '"') quoted = !quoted;
        else if (ch === "," && !quoted) out.push("");
        else out[out.length - 1] += ch;
    }
    return out;
}

const fixtures = new Map();
for (const line of csv.trim().split("\n")) {
    const [name, ...row] = fields(line);
    if (!fixtures.has(name)) fixtures.set(name, []);
    fixtures.get(name).push(row);
}
const units = [...fixtures.keys()].filter(name => name.startsWith("FMU2"));
assert.equal(units.length, 5);
let compared = 0;
for (const name of units) {
    const xml = await fmiUnitDescription(module, name);
    const rows = await readModelDescription(module, xml);
    assert.deepEqual(rows, fixtures.get(name), name);
    compared += rows.length;
}
assert.ok(compared > 300, `${compared} rows`);

// Rejections: unknown units, broken descriptions and the size limit.
await assert.rejects(fmiUnitDescription(module, "FMU2cs_Nothing"), RangeError);
const good = await fmiUnitDescription(module, "FMU2cs_WheeledVehiclePtrain");
for (const [from, to] of [["fmiVersion=\"2.0\"", "fmiVersion=\"1.0\""], ["<Real", "<Float128"],
    ["causality=\"input\"", "causality=\"sideways\""], ["dependencies=\"", "dependencies=\"9999 "]]) {
    assert.ok(good.includes(from), from);
    await assert.rejects(readModelDescription(module, good.replace(from, to)), RangeError, to);
}
// The largest accepted text, and one byte more, on one instance.
const { exports: wasm } = await WebAssembly.instantiate(module);
const encoded = new TextEncoder().encode(good);
function parseRaw(size) {
    const at = wasm.input_buffer(size) >>> 0;
    const bytes = new Uint8Array(wasm.memory.buffer, at, size);
    bytes.fill(32);
    bytes.set(encoded);
    return wasm.fmi_description_rows();
}
assert.ok(parseRaw(4194304) > 0);
assert.ok(parseRaw(4194305) < 0);
assert.ok(wasm.memory.buffer.byteLength < 96 * 1024 * 1024, `${wasm.memory.buffer.byteLength}`);
await assert.rejects(readModelDescription(module, good + " ".repeat(4194304)), RangeError);
console.log(`fmi-description: ${units.length} units, ${compared} rows`);
