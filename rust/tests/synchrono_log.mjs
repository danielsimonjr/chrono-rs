// SynLog through Wasm (createSynLog) against synchrono-log.csv
// (src/tests/rust/synchrono-log.sh): the prefix before SetLogNodeID and after
// each id set, byte for byte. Usage: node rust/tests/synchrono_log.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynLog } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const rows = readFileSync(new URL("synchrono-log.csv", import.meta.url), "utf8").trim().split("\n").map(r => r.split(",").map(Number));
assert.equal(rows.length, 6);
const log = await createSynLog(wasm);
for (const [c, id, ...bytes] of rows) {
    if (id !== -2) log.setLogNodeID(id);
    assert.equal(log.nodeId, id === -2 ? null : id);
    assert.equal(log.prefix(), String.fromCharCode(...bytes), `case ${c}`);
    assert.equal(log.line("text"), String.fromCharCode(...bytes) + "text");
}
assert.throws(() => log.setLogNodeID(1.5));
assert.throws(() => log.setLogNodeID(2 ** 31));
assert.equal(log.nodeId, 2147483647);
console.log(`synchrono log ok ${rows.length} rows`);
