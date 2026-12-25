// ChArchiveOutJSON and ChArchiveOutBinary over the archive model through Wasm against
// archive-heads.csv (src/tests/rust/archive-model.sh): text and stream byte for byte,
// values that JSON cannot hold, and the limits.
// Usage: node rust/tests/archive_heads.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { archiveBinary, archiveJson, readArchiveBinary, readArchiveJson } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const csv = readFileSync(new URL("archive-heads.csv", import.meta.url), "utf8").trimEnd().split("\n");
const model = JSON.parse(readFileSync(new URL("archive-model.json", import.meta.url), "utf8"));
const label = l => model.objects.findIndex(o => o.containerName === l);
const rest = start => csv.filter(l => l.startsWith(start)).map(l => l.slice(start.length));
const hex = bytes => Buffer.from(bytes).toString("hex");

const cases = {
    default: {}, "no-versions": { useVersions: false }, "versions-unclustered": { clusterClassVersions: false },
    "cut-all": { cutAllPointers: true }, "cut-shallow": { cutShallowPointers: true, emptyShallowContainers: true },
    "cut-some": { cutPointers: [label("leafB"), label("free")] }, external: { externalPointers: [[label("leafA"), 77]] },
    "external-tags": { externalTags: [12, 7] }, gettag: { useGetTagAsId: true, compiledQuirks: true },
};
let lines = 0;
for (const [name, options] of Object.entries(cases)) {
    const root = structuredClone(model);
    if (name === "external-tags") root.objects[root.root].members = root.objects[root.root].members.filter(m => m.name !== "nul");
    for (const full of name === "default" ? [true, false] : [true]) {
        const want = rest(`json,${name},${+full},`).map(l => l.slice(l.indexOf(",") + 1) + "\n");
        assert.equal(await archiveJson(wasm, root, { ...options, fullPrecision: full }), want.join(""), name);
        lines += want.length;
    }
    assert.equal(hex(await archiveBinary(wasm, root, options)), rest(`binary,${name},`)[0], name);
}
assert.equal(lines, csv.filter(l => l.startsWith("json,")).length);

// Strings with a quote, a backslash or a control character. Infinity and NaN have no JSON
// form of the model; the native replay covers them.
const odd = (s, d, f) => ({ objects: [{ type: "3Odd", members: [
    { name: 's"q', kind: "string", value: s }, { name: "d", kind: "double", value: d }, { name: "f", kind: "float", value: f }] }], root: 0 });
for (const [name, s] of [["quote", 'a"b\\c\n'], ["nul", "ab\0cd"]]) {
    const options = { rootName: "o" }, quirks = { ...options, compiledQuirks: true };
    const row = kind => rest(`text,${name},${kind},`)[0].split(",")[0];
    assert.equal(hex(Buffer.from(await archiveJson(wasm, odd(s, 1, 2), quirks))), row("json"));
    assert.equal(hex(Buffer.from(await archiveJson(wasm, odd(s, 1, 2), { ...quirks, fullPrecision: false }))), row("six"));
    assert.equal(hex(await archiveBinary(wasm, odd(s, 1, 2), quirks)), row("binary"));
    const text = await archiveJson(wasm, odd(s, 1, 2), options);
    assert.deepEqual(JSON.parse(text), { o: { 's"q': s, d: 1, f: 2 } });
    const back = await readArchiveJson(wasm, odd("", 0, 0), text, options);
    const stream = await archiveBinary(wasm, odd(s, 1, 2), options);
    assert.equal((await readArchiveBinary(wasm, odd("", 0, 0), stream, options)).ascii, back.ascii);
    await assert.rejects(readArchiveBinary(wasm, odd("", 0, 0), stream.subarray(0, -1), options), /Invalid number after 'f'/);
    await assert.rejects(readArchiveBinary(wasm, odd("", 0, 0), Uint8Array.of(...stream, 0), options), /1 bytes follow/);
}
await assert.rejects(archiveBinary(wasm, model, { longBytes: 5 }), /longBytes/);
await assert.rejects(archiveBinary(wasm, model, { longBytes: 4 }), /unsigned long/);

// Limits: 8 MiB of text or stream, from a small model whose items name one object.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const run = (kind, m, options = {}) => {
    const bytes = new TextEncoder().encode(JSON.stringify({ model: m, options }));
    // The input buffer can grow the memory: ask for it first.
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.archive_model_run(kind);
};
const LIMIT = 8 << 20;
const many = (n, extra) => ({ objects: [
    { type: "S", members: [{ name: "s", kind: "string", value: "x".repeat(1 << 20) }] },
    { type: "L", members: [{ name: "v", kind: "list", type: "V", items: Array(n).fill({ kind: "object", value: 0 }) },
        { name: "e", kind: "string", value: "y".repeat(extra) }] }], root: 1 });
for (const kind of [5, 6]) {
    const size = run(kind, many(7, 0));
    assert.ok(size > 7 << 20);
    assert.equal(run(kind, many(7, LIMIT - size)), LIMIT);
    assert.ok(run(kind, many(7, LIMIT - size + 1)) < 0);
}
// The largest stream that is read, and one byte more.
const word = s => ({ objects: [{ type: "S", members: [{ name: "s", kind: "string", value: s }] }], root: 0 });
for (const extra of [0, 1]) {
    const text = "x".repeat((1 << 20) - 8 + extra), stream = await archiveBinary(wasm, word(text));
    assert.equal(stream.length, (1 << 20) + extra);
    if (extra) await assert.rejects(readArchiveBinary(wasm, word(""), stream), /over 1 MiB/);
    else assert.ok((await readArchiveBinary(wasm, word(""), stream)).ascii.includes(text));
}
const largest = extra => hex(Buffer.concat([Buffer.from("f8ff0f0000000000", "hex"), Buffer.alloc((1 << 20) - 8, 120), Buffer.alloc(extra)]));
const ascii = run(4, word(""), { bytes: largest(0) });
assert.ok(ascii > 1 << 20);
assert.ok(run(4, word(""), { bytes: largest(1) }) < 0);
const items = { objects: [{ type: "L", members: [{ name: "v", kind: "list", type: "V", items: Array.from({ length: 130_000 }, () => ({ kind: "bool", value: true })) }] }], root: 0 };
assert.ok(run(5, items) > 130_000 && run(6, items) > 130_000);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
console.log(`archive-heads: ${lines} JSON lines, 9 streams; ${raw.memory.buffer.byteLength / 2 ** 20} MiB`);
