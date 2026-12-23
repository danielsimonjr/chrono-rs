// The Wasm readers of ChVehicleCosimTerrainNodeChrono (createCosimTerrainTypes)
// replay vehicle-cosim-terrain-types.csv, the table of the native test
// vehicle_cosim_terrain_types.rs: exact names, codes and sizes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCosimTerrainTypes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("vehicle-cosim-terrain-types.csv", import.meta.url), "utf8");
const t = await createCosimTerrainTypes(module);
const text = async source => source.startsWith("hex:")
    ? new TextDecoder().decode(Uint8Array.from(source.slice(4).match(/../g) ?? [], h => parseInt(h, 16)))
    : readFile(new URL(`../../${source}`, import.meta.url), "utf8");

const counts = { N: 0, S: 0, F: 0 };
for (const line of csv.trim().split("\n")) {
    const f = line.split(",");
    counts[f[0]]++;
    if (f[0] === "N") assert.equal(t.typeName(Number(f[1])), f[2], line);
    else if (f[0] === "S") assert.equal(t.typeFromString(f[1]), t.typeName(Number(f[2])), line);
    else {
        const spec = await text(f[1]);
        assert.equal(t.typeFromSpec(spec), t.typeName(Number(f[2])), line);
        assert.deepEqual(t.sizeFromSpec(spec), [Number(f[3]), Number(f[4])], line);
    }
}
assert.deepEqual(counts, { N: 6, S: 11, F: 17 });

// Rejections, the size limit and the memory they leave.
assert.throws(() => t.typeName(6), RangeError);
assert.throws(() => t.typeFromSpec('{"Type": 3}'), RangeError);
assert.throws(() => t.sizeFromSpec('{"Patch dimensions": {"Length": 2}}'), RangeError);
const pad = n => '{"Type": "SCM"}' + " ".repeat(n - 15);
assert.equal(t.typeFromSpec(pad(65536)), "SCM");
assert.throws(() => t.typeFromSpec(pad(65537)), RangeError);
assert.throws(() => t.typeFromString("x".repeat(65537)), RangeError);
assert.equal(t.typeFromSpec("{}"), "UNKNOWN");
assert.ok(t.memoryBytes() < 96 * 2 ** 20);
console.log("vehicle_cosim_terrain_types.mjs: ok");
