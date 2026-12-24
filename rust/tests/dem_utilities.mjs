// Replays dem-utilities.csv through Wasm: materialPropertyCombine
// (relative tolerance 1e-15) and pretty_format_bytes (equal texts) of
// ChDemUtilities.h.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { demMaterialPropertyCombine, demPrettyFormatBytes } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const text = await readFile(new URL("dem-utilities.csv", import.meta.url), "utf8");
let combined = 0, formatted = 0, largest = 0;
for (const line of text.trim().split("\n")) {
    const fields = line.split(",");
    if (fields[0] === "0") {
        const [y1, y2, nu1, nu2, e, g] = fields.slice(1).map(Number);
        const result = await demMaterialPropertyCombine(module, { young: [y1, y2], poisson: [nu1, nu2] });
        largest = Math.max(largest, Math.abs(result.young - e) / e, Math.abs(result.shear - g) / g);
        combined++;
    } else {
        // The printed value as written, its number of characters and the unit code.
        assert.equal(fields[2].length, Number(fields[3]));
        const text = `${fields[2]} ${["B", "KiB", "MiB", "GiB"][Number(fields[4])]}`;
        assert.equal(await demPrettyFormatBytes(module, BigInt(fields[1])), text, line);
        formatted++;
    }
}
assert.ok(largest <= 1e-15, String(largest));
assert.deepEqual([combined, formatted], [400, 57]);
assert.equal(await demPrettyFormatBytes(module, 1536), "1.5 KiB");
await assert.rejects(demPrettyFormatBytes(module, -1), RangeError);
await assert.rejects(demPrettyFormatBytes(module, 1n << 64n), RangeError);
await assert.rejects(demPrettyFormatBytes(module, 0.5), RangeError);
await assert.rejects(demMaterialPropertyCombine(module, { young: [0, 1], poisson: [0.3, 0.3] }), RangeError);
console.log(`dem_utilities.mjs: ${combined + formatted} rows, largest error ${largest}`);
