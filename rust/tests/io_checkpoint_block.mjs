// ChCheckpointWriter, ChCheckpointReader and the block lines of ChCheckpointASCII through Wasm,
// against src/tests/rust/io-checkpoint-block.sh: the WriteBlock text byte for byte, the values
// read back to the bit (tolerance 0) and the messages of the failures.
// node rust/tests/io_checkpoint_block.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCheckpointReader, createCheckpointWriter } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const table = await readFile(new URL("io-checkpoint-block.txt", import.meta.url), "utf8");
const line = (kind, name) => {
    const prefix = `${kind} ${name} `;
    const found = table.split("\n").find(l => l.startsWith(prefix));
    assert.ok(found !== undefined, prefix);
    return found.slice(prefix.length);
};
// The C++ table prints 17 digits; compare numbers by value and other tokens as text.
const normalized = text => text.split(" ").map(t => (Number.isNaN(Number(t)) || t.startsWith("x") ? t : String(Number(t)))).join(" ");
const hex = bytes => "x" + Array.from(bytes, b => b.toString(16).padStart(2, "0")).join("");

// Writer: the same sequence as the C++ generator.
const inner = await createCheckpointWriter(module);
inner.write(2.5);
inner.writeBytes(new Uint8Array([0xde, 0xad]));
const empty = await createCheckpointWriter(module);
assert.equal(empty.toText(), line("block", "empty"));
assert.ok(empty.isEmpty());
const w = await createCheckpointWriter(module);
for (const v of [0.1, -0, 1e300, -1 / 3, -2.5e-308]) w.write(v);
w.writeInt(42);
w.writeInt(-7);
w.write(9007199254740993);
w.writeVector([1, -2.25, 1e-9]);
w.writeQuaternion([0.5, 0.5, -0.5, 0.5]);
w.writeValues([]);
w.writeValues([3, 0.125, -1e-300]);
w.writeMatrix(2, 3, [1, 4, 2, 5, 3, 6]);
w.writeBytes(new Uint8Array());
w.writeBytes(new Uint8Array([0x00, 0x0f, 0xf0, 0xff, 0x7a]));
w.writeBlock(inner);
w.writeBlock(empty);
await w.writeIndexedBlocks(4, (i, b) => {
    if (i === 1 || i === 3) { b.write(10 * i); b.writeVector([i, 0, -1]); }
});
assert.equal(w.toText(), line("block", "main"));
const [entries, , notEmpty] = line("count", "main").split(" ").map(Number);
assert.equal(w.getNumEntries(), entries);
assert.ok(!w.isEmpty() && notEmpty === 1);
const tiny = await createCheckpointWriter(module);
tiny.write(5e-324);
tiny.write(-1e-310);
assert.equal(tiny.toText(), line("block", "subnormal"));

// Reader: the values read back.
const r = await createCheckpointReader(module, w.toText());
const out = [];
for (let k = 0; k < 5; k++) out.push(r.read());
for (let k = 0; k < 3; k++) out.push(r.readInt());
out.push(...r.readVector(), ...r.readQuaternion());
const [e, f] = [r.readValues(), r.readValues()];
out.push(e.length, f.length, ...f);
const m = r.readMatrix();
out.push(m.rows, m.cols, ...m.data);
out.push(hex(r.readBytes()), hex(r.readBytes()));
const nested = await r.readBlock(), none = await r.readBlock();
out.push(nested.read(), hex(nested.readBytes()), nested.isAtEnd() ? 1 : 0, none.isAtEnd() ? 1 : 0);
await r.readIndexedBlocks(4, (i, b) => out.push(i, b.read(), ...b.readVector()));
out.push(r.isAtEnd() ? 1 : 0);
assert.equal(normalized(out.map(v => (typeof v === "number" ? (Object.is(v, -0) ? "-0" : String(v)) : v)).join(" ")),
    normalized(line("read", "main")));
r.checkAtEnd();
assert.ok(Object.is(out[1], -0));

// Failures: the messages of the C++ exceptions.
const reader = text => createCheckpointReader(module, text);
const message = async run => { try { await run(); return "none"; } catch (err) { return err.message; } };
const cases = {
    "number-from-bytes": async () => (await reader("1 xab")).read(),
    "bytes-from-number": async () => (await reader("1 2.5")).readBytes(),
    "past-end": async () => (await reader("2 1 2")).readVector(),
    "nested-past-end": async () => (await reader("3 5 1 2")).readBlock(),
    "index-range": async () => (await reader("4 1 7 1 0.5")).readIndexedBlocks(4, (_, b) => b.read()),
    "unread-in-indexed": async () => (await reader("5 1 2 2 0.5 0.25")).readIndexedBlocks(4, (_, b) => b.read()),
    "unread": async () => { const x = await reader("2 1 2"); x.read(); x.checkAtEnd(); },
    "matrix-dimensions": async () => (await reader("4 1 2 0.5 0.25")).readMatrix(2, 2),
    "vector-dimensions": async () => (await reader("4 1 2 0.5 0.25")).readMatrix(undefined, 1),
    "number-overflow": () => createCheckpointReader(module, "1 1e400", { compiledQuirks: true }),
    "number-underflow": () => createCheckpointReader(module, "1 -0.1e-400", { compiledQuirks: true }),
    "truncated": () => reader("3 1 2"),
    "subnormal": () => createCheckpointReader(module, line("block", "subnormal"), { compiledQuirks: true }),
};
for (const [name, run] of Object.entries(cases)) assert.equal(await message(run), line("error", name), name);
// The documented behaviour reads the subnormal numbers back exactly.
const sub = await reader(line("block", "subnormal"));
assert.equal(sub.read(), 5e-324);
assert.equal(sub.read(), -1e-310);

// Rejected reads leave the reader unchanged.
const kept = await reader("3 1 xff 2");
assert.equal(kept.read(), 1);
for (const bad of [() => kept.read(), () => kept.readVector(), () => kept.readValues()]) assert.throws(bad, Error);
await assert.rejects(kept.readBlock(), Error);
assert.equal(kept.getPosition(), 1);
assert.deepEqual(Array.from(kept.readBytes()), [0xff]);
const indexed = await reader("5 1 3 2 0.5 0.25");
await assert.rejects(indexed.readIndexedBlocks(4, (_, b) => b.read()), /unread data left in block/);
assert.equal(indexed.getPosition(), 0);
await assert.rejects(indexed.readIndexedBlocks(4, () => { throw new Error("load"); }), /load/);
assert.equal(indexed.getPosition(), 0);
for (const bad of ["", "   ", "1 0 999", "0 x", "1 x123", "1 x1g", "x", "2 1 nope", "1 xabc", "1 xzz", "-1", "1 x+f", "1 1.5abc", "1 1e400", "1 -0.1e-400"]) {
    await assert.rejects(reader(bad), /Malformed checkpoint data block/, bad);
}
assert.equal((await reader("0")).isAtEnd(), true);
assert.equal((await createCheckpointReader(module, "", { compiledQuirks: true })).isAtEnd(), true);
const legacy = await createCheckpointReader(module, "1 0 999", { compiledQuirks: true });
assert.equal(legacy.read(), 0);
assert.ok(legacy.isAtEnd());
assert.equal((await reader("1 2")).isAtEnd(), false);
const row = await reader("4 1 2 0.5 0.25");
assert.throws(() => row.readMatrix(2), /matrix dimensions do not match/);
assert.throws(() => row.readMatrix(1.5), RangeError);
assert.deepEqual(row.readMatrix(1), { rows: 1, cols: 2, data: [0.5, 0.25] });
await assert.rejects(reader(`${(1 << 20) + 1} 1`));
await assert.rejects(createCheckpointReader(module, " ".repeat((32 << 20) + 1)), RangeError);
await assert.rejects(createCheckpointReader(module, 7), RangeError);

// Writer limits: a refused write leaves the writer unchanged.
const limited = await createCheckpointWriter(module);
assert.throws(() => limited.writeMatrix(2, 2, [1, 2, 3]), RangeError);
assert.throws(() => limited.write(NaN), RangeError);
assert.throws(() => limited.writeInt(0.5), RangeError);
assert.throws(() => limited.writeVector([1, 2]), RangeError);
assert.throws(() => limited.writeBytes([1, 2]), RangeError);
assert.throws(() => limited.writeValues(new Float64Array(1 << 20)), RangeError);
assert.throws(() => limited.writeBlock("2 1"), RangeError);
assert.throws(() => limited.writeBlock("1 0 999"), RangeError);
assert.ok(limited.isEmpty());
// The largest accepted writer: 2^20 entries, then one more is refused.
limited.writeValues(new Float64Array((1 << 20) - 1));
assert.equal(limited.getNumEntries(), 1 << 20);
assert.throws(() => limited.write(1), RangeError);
await assert.rejects(limited.writeIndexedBlocks(2, (_, b) => b.write(1)), RangeError);
assert.equal(limited.getNumEntries(), 1 << 20);
// Room for the count and the index of a block, but not for the block.
const narrow = await createCheckpointWriter(module);
narrow.writeValues(new Float64Array((1 << 20) - 4));
await assert.rejects(narrow.writeIndexedBlocks(1, (_, b) => b.write(1)), RangeError);
assert.equal(narrow.getNumEntries(), (1 << 20) - 3);
// The longest line: 2^20 numbers of 17 digits and 3 MiB of bytes read back.
const longest = await createCheckpointWriter(module);
longest.writeBytes(new Uint8Array(3 << 20).fill(0xa5));
assert.throws(() => longest.writeBytes(new Uint8Array(1)), RangeError);
longest.writeValues(new Float64Array((1 << 20) - 2).fill(-2.5e-308));
const bigText = longest.toText();
assert.ok(bigText.length > 30 << 20 && bigText.length <= 32 << 20, `${bigText.length}`);
const big = await createCheckpointReader(module, bigText);
assert.equal(big.readBytes().length, 3 << 20);
assert.equal(big.readValues().length, (1 << 20) - 2);
assert.ok(big.isAtEnd());
for (const used of [limited.memoryBytes(), longest.memoryBytes(), big.memoryBytes()]) assert.ok(used < 96 * 1024 * 1024, `${used} bytes`);
// The largest blocks through the calls that hold a block twice: 2^20 entries of one byte or of
// the longest number, nested in a reader and a writer, and refused by a full writer.
const most = 1 << 20;
for (const token of ["xaa", "-2.4999999999999998e-308"]) {
    const block = n => `${n}${` ${token}`.repeat(n)}`;
    const outer = await reader(`${most} ${block(most - 1)}`);
    await assert.rejects(outer.readIndexedBlocks(1, () => {}), Error);
    assert.equal((await outer.readBlock()).memoryBytes() > 0, true);
    const single = await reader(`${most} 1 0 ${block(most - 3)}`);
    await assert.rejects(single.readIndexedBlocks(1, () => {}), /unread data left in block/);
    assert.equal(single.getPosition(), 0);
    const holder = await createCheckpointWriter(module);
    await holder.writeIndexedBlocks(1, (_, b) => b.writeBlock(block(most - 4)));
    assert.equal(holder.getNumEntries(), most);
    for (let k = 0; k < 3; k++) {
        assert.throws(() => holder.writeBlock(block(most - 1)), RangeError);
        assert.ok(holder.toText().length > 4 << 20);
    }
    const doubled = await createCheckpointWriter(module);
    doubled.writeValues(new Float64Array(most - 3));
    doubled.write(1);
    doubled.writeBlock("0");
    assert.throws(() => doubled.writeBlock(block(most - 1)), RangeError);
    for (const used of [outer, single, holder, doubled].map(x => x.memoryBytes())) {
        assert.ok(used < 96 * 1024 * 1024, `${token}: ${used} bytes`);
    }
}
// An indexed read inside another one: each returns to its own start.
const twice = await reader("9 1 0 6 1 0 3 1 2 3 5");
await assert.rejects(twice.readIndexedBlocks(1, (_, b) => b.readIndexedBlocks(1, (_, c) => c.read())), /unread data/);
assert.equal(twice.getPosition(), 0);
console.log(`io_checkpoint_block: ${entries} entries, ${out.length} values read, ${Object.keys(cases).length} failures; largest error 0`);
