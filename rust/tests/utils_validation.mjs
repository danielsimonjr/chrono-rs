// Replay utils-validation.csv (utils::ChValidation) through Wasm, norms bit for bit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { validateData } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const cases = new Map();
for (const line of (await readFile(new URL("utils-validation.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const row = line.split(",").map(Number);
    if (!cases.has(row[1])) cases.set(row[1], { tables: [[], []], norms: [], tests: [] });
    const c = cases.get(row[1]);
    if (row[0] === 0) c.tables[row[2]].push(row.slice(4));
    else if (row[0] === 1) c.norms.push(row.slice(3));
    else if (row[0] === 2) c.ok = row[2] === 1;
    else if (row[0] === 3) c.tests.push(row.slice(2));
    else c.fileOk = row[2] === 1;
}
const columns = rows => rows[0].map((_, k) => rows.map(r => r[k]));
const text = (rows, comments) => (comments ? "# validation table\n#\n" : "") +
    rows[0].map((_, k) => k ? `x${k}` : "time").join(" ") + "\n" + rows.map(r => r.join(" ")).join("\n") + "\n";
const KINDS = ["L2", "RMS", "INF"];
let compared = 0;
for (const [id, c] of cases) {
    const sim = columns(c.tables[0]);
    const ref = c.tables[1].length ? columns(c.tables[1]) : null;
    let v = null;
    try { v = await validateData(module, sim, ref); } catch (e) { assert.ok(e instanceof RangeError); }
    assert.equal(v !== null, c.ok, `case ${id}`);
    if (v) {
        c.norms.forEach(([l2, rms, inf], k) => {
            assert.equal(v.l2[k], l2); assert.equal(v.rms[k], rms); assert.equal(v.inf[k], inf);
            compared += 3;
        });
    }
    for (const [t, tolerance, pass] of c.tests) {
        assert.equal(v !== null && v.passes(KINDS[t], tolerance), pass === 1, `case ${id} ${t}`);
    }
    // The same tables as data file text.
    let f = null;
    try {
        f = await validateData(module, text(c.tables[0], true), ref && text(c.tables[1], false));
    } catch (e) { assert.ok(e instanceof RangeError); }
    assert.equal(f !== null && f.passes("RMS", 1e3), c.fileOk, `file case ${id}`);
}
assert.equal(compared, 63);
// Rejections: ragged and non-finite columns, malformed text, one column only.
// A header line of 4097 names (each name allocates a column) is rejected.
for (const bad of [[[0, 1], [2]], [[0, 1], [2, NaN]], "t x\n0 a\n", "t x\n0 1\n\n", [[0, 1]],
    "a ".repeat(4097) + "\n" + "0 ".repeat(4097)]) {
    await assert.rejects(() => validateData(module, bad));
}
console.log(`utils_validation: ${cases.size} cases, ${compared} norms equal to C++`);
