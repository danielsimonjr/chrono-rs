// Replay core-link-mask.csv through Wasm with the compiled copy, then check
// that the documented copy keeps the active flags. Exact comparison.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkMasks } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-link-mask.csv", import.meta.url), "utf8");
const expected = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(expected.length, 15);

async function run(compiledQuirks) {
    const { a: m, b: c } = await createLinkMasks(module);
    const d = (await createLinkMasks(module)).a;
    const rows = [];
    const emit = (step, value, mask) => rows.push([step, value, ...mask.state()]);
    m.lf();
    emit(0, -1, m);
    m.setLockMask([true, true, true, false, true, true, false]);
    emit(1, -1, m);
    for (let i = 0; i < 7; i++) m.setValid(i, true);
    emit(2, -1, m);
    m.setMode(2, 2);
    m.setMode(3, 3);
    m.setCompliance(5, 1e-6);
    emit(3, -1, m);
    emit(4, m.setAllDisabled(true), m);
    emit(5, m.setAllDisabled(true), m);
    m.setAllDisabled(false);
    emit(6, m.setAllBroken(true), m);
    m.setAllBroken(false);
    m.setRedundant(1, true);
    m.setActive(0, false);
    emit(7, -1, m);
    c.copyFrom(m, compiledQuirks);
    emit(8, Number(c.isEqual(m)), c);
    c.setBroken(1, true);
    emit(9, Number(c.isEqual(m)), c);
    c.setBroken(1, false);
    c.setCompliance(2, 2e-6);
    emit(10, Number(c.isEqual(m)), c);
    m.setLength(7);
    emit(11, -1, m);
    m.setLength(3);
    emit(12, -1, m);
    m.add(true, 2);
    emit(13, -1, m);
    d.reset(2);
    d.setValid(0, true);
    emit(14, -1, d);
    return rows;
}

assert.deepEqual(await run(true), expected);
const documented = await run(false);
for (const [i, row] of documented.entries()) {
    if (i >= 8 && i <= 10) {
        assert.notDeepEqual(row, expected[i]);
        assert.equal(row[3], 4);
    } else {
        assert.deepEqual(row, expected[i]);
    }
}
assert.equal(documented[8][1], 1);

// Rejections keep the masks.
const { a, b } = await createLinkMasks(module);
a.lf();
a.setValid(0, true);
const before = a.state();
for (const call of [() => a.setMode(0, 4), () => a.setValid(7, true), () => a.setCompliance(0, -1),
    () => a.setCompliance(0, NaN), () => a.setLength(4097), () => a.reset(1.5), () => a.setValid(0, 1),
    () => a.setLockMask([true]), () => b.setLockMask([true, true, true, true, true, true, true])]) {
    assert.throws(call, RangeError);
}
assert.deepEqual(a.state(), before);
a.reset(4096);
assert.throws(() => a.add(true, 1), RangeError);
assert.equal(a.state()[0], 4096);
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.ok(Number.isNaN(wasm.link_mask_op(2, 1, 0, 0)));
assert.ok(Number.isNaN(wasm.link_mask_op(0, 16, 0, 0)));
assert.ok(Number.isNaN(wasm.link_mask_op(0, 14, 5, 0)));
assert.equal(wasm.link_mask_state(2), -1);
console.log(`core-link-mask: ${expected.length} rows, Wasm matches`);
