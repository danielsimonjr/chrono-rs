// ChArchiveIn, ChArchiveInJSON and ChArchiveInXML through Wasm against archive-in.csv and archive-in-xml.csv
// (src/tests/rust/archive-in.sh): the ChArchiveOutASCII text of each document read,
// the rejection messages, the reader state, and the input limits.
// Usage: node rust/tests/archive_in.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { readArchiveBinary, readArchiveJson, readArchiveXml, archiveAscii } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const csv = readFileSync(new URL("archive-in.csv", import.meta.url), "utf8").trim().split("\n");
const skeleton = JSON.parse(readFileSync(new URL("archive-in.json", import.meta.url), "utf8"));
const model = { objects: skeleton.objects, root: skeleton.root };
const head = (line, n) => { const f = line.split(","); return [...f.slice(0, n - 1), f.slice(n - 1).join(",")]; };

const parse = (rows, edit) => {
    const cases = new Map();
    for (const line of rows) {
        const [kind, name] = line.split(",", 2);
        if (kind === "binary" || kind === "base") continue;
        if (kind === "doc") cases.set(name, { doc: edit(head(line, 3)[2]), result: [] });
        const c = cases.get(name);
        if (kind === "set") {
            const f = head(line, 7);
            c.options = {
                templates: skeleton.templates, tolerate: f[2] === "1", useVersions: f[3] === "1",
                clusterClassVersions: f[4] === "1", rebindOnConflict: f[5] === "1",
                externals: f[6] ? f[6].split(";").map(e => { const [id, l] = e.split("="); return [Number(id), skeleton.externals[l]]; }) : [],
            };
        } else if (kind === "result") { const f = head(line, 4); c.result[Number(f[2])] = f[3]; }
        else if (kind === "lines") c.lines = Number(line.split(",")[2]);
        else if (kind === "reject") c.reject = head(line, 3)[2];
        else if (kind === "state") c.state = line.split(",").slice(2);
    }
    return cases;
};
const replay = async (cases, read) => {
    let reads = 0;
    for (const [name, c] of cases) {
        if (c.reject !== undefined) {
            await assert.rejects(read(wasm, model, c.doc, c.options), e => {
                assert.ok(e instanceof RangeError, name);
                if (name !== "syntax") assert.equal(e.message.replaceAll("\n", " "), c.reject, name);
                return true;
            });
            continue;
        }
        const got = await read(wasm, model, c.doc, c.options);
        assert.equal(got.ascii, c.result.map(l => l + "\n").join(""), name);
        assert.deepEqual([+got.canTolerate, +got.tolerate, got.counter], [+c.state[0], +c.state[1], +c.state[3]], name);
        const want = new Map(c.state[4] ? c.state[4].split(";").map(e => e.split("=")) : []);
        assert.equal(got.versions.length, want.size, name);
        for (const [cls, v] of got.versions) if (want.get(cls) !== "?") assert.equal(String(v), want.get(cls), name);
        reads++;
    }
    return reads;
};
const cases = parse(csv, t => t.replaceAll("\t", ","));
assert.equal(cases.size, 120);
const reads = await replay(cases, readArchiveJson);
assert.equal(reads, 59);
// ChArchiveInXML: a document is a change of the base document, by byte offsets, and a
// result holds the lines that differ from those of the case base.
const xmlRows = readFileSync(new URL("archive-in-xml.csv", import.meta.url), "utf8").trimEnd().split("\n");
const unescape = t => t.replace(/\\(.)/g, (_, c) => ({ n: "\n", r: "\r", 0: "\0" })[c] ?? c);
const base = unescape(xmlRows[0].slice(5));
const xmlCases = parse(xmlRows, t => {
    const [at, count, text] = head("," + t, 4).slice(1);
    return base.slice(0, Number(at)) + unescape(text) + base.slice(Number(at) + Number(count));
});
for (const c of xmlCases.values())
    if (c.lines !== undefined) c.result = Array.from({ length: c.lines }, (_, k) => c.result[k] ?? xmlCases.get("base").result[k]);
assert.equal(xmlCases.size, 552);
const xmlReads = await replay(xmlCases, readArchiveXml);
assert.equal(xmlReads, 290);
// ChArchiveInBinary: streams in hexadecimal; seven are damaged, and refused here.
const binaryRows = readFileSync(new URL("archive-in-binary.csv", import.meta.url), "utf8").trimEnd().split("\n");
const damaged = binaryRows.filter(l => l.startsWith("damaged,")).map(l => l.split(",")[1]);
const binaryCases = parse(binaryRows.filter(l => !l.startsWith("damaged,")), t => Uint8Array.from(Buffer.from(t, "hex")));
assert.deepEqual([binaryCases.size, damaged.length], [21, 7]);
for (const name of damaged) {
    const c = binaryCases.get(name);
    await assert.rejects(readArchiveBinary(wasm, model, c.doc, c.options), /^RangeError: Invalid .* after '/, name);
    binaryCases.delete(name);
}
await assert.rejects(readArchiveBinary(wasm, model, binaryCases.get("trailing").doc, binaryCases.get("trailing").options), /4 bytes follow/);
binaryCases.get("trailing").doc = binaryCases.get("trailing").doc.slice(0, -4);
const binaryReads = await replay(binaryCases, readArchiveBinary);
assert.equal(binaryReads, 10);
// The tolerance of ChArchiveInBinary: it cannot tolerate missing tokens.
const bin = csv.find(l => l.startsWith("binary,")).split(",")[1];
const asBinary = await readArchiveJson(wasm, model, cases.get("base").doc, { ...cases.get("base").options, binary: true, tolerate: true });
assert.deepEqual([+asBinary.canTolerate, asBinary.tolerate], [+bin, false]);
// A read that is not tolerated leaves nothing behind: the next read starts from the model.
assert.equal(await archiveAscii(wasm, model), cases.get("no-root-tolerant").result.map(l => l + "\n").join(""));

// Limits on one instance: one read adds at most 2^18 values (items and template copies),
// the document is at most 1 MiB and the input at most 4 MiB. The worst cases (the most
// values a read may add, as vector items and as copies of the largest template a 4 MiB
// model holds) stay below 96 MiB.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const call = (options, m = model) => {
    const bytes = new TextEncoder().encode(JSON.stringify({ model: m, options: { templates: skeleton.templates, tolerate: true, ...options } }));
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.archive_model_run(4);
};
const READ = 1 << 18;
const withVec = n => `{"root":{"vec":[${"0,".repeat(n - 1)}0]}}`;
const padded = (t, n) => t.replace("{", "{" + " ".repeat(n - t.length));
assert.ok(call({ document: withVec(READ) }) > READ * 9);
assert.ok(call({ document: withVec(READ + 1) }) < 0);
assert.ok(call({ document: padded(withVec(10), 1 << 20) }) > 0);
assert.ok(call({ document: padded(withVec(10), (1 << 20) + 1) }) < 0);
const n = 140_000;
const big = { objects: [
    { type: "T", members: [{ name: "v", kind: "list", type: "V", items: Array.from({ length: n }, () => ({ kind: "double", value: 0 })) }] },
    { type: "R", members: [{ name: "p", kind: "list", type: "L", items: [], item: { kind: "shared", target: null, type: "T" } }] }], root: 1 };
const copies = k => `{"root":{"p":[${Array.from({ length: k }, (_, i) => `{"_object_ID":${i + 1}}`).join(",")}]}}`;
assert.ok(JSON.stringify(big).length > 3.9e6);
assert.ok(call({ document: copies(1), templates: [0] }, big) > 0);
assert.ok(call({ document: copies(2), templates: [0] }, big) < 0);
// Copies of a template with 3.9 MB of text: two copies dump within the 8 MiB of ASCII
// text, four are read but not dumped, and the fifth passes the 16 MiB of copied text.
const text = { objects: [{ type: "T", members: [{ name: "s", kind: "string", value: "x".repeat(3_900_000) }] }, big.objects[1]], root: 1 };
assert.ok(call({ document: copies(2), templates: [0] }, text) > 7_800_000);
assert.ok(call({ document: copies(4), templates: [0] }, text) < 0);
assert.ok(call({ document: copies(30), templates: [0] }, text) < 0);
await assert.rejects(readArchiveJson(wasm, text, copies(5), { templates: [0], tolerate: true }), /too much text/);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
// The documents of 1 MiB with the most elements, attributes, texts and items.
const xmlLimit = { xml: true, tolerate: true };
const fill = (a, unit, z) => a + unit.repeat(Math.floor(((1 << 20) - a.length - z.length) / unit.length)) + z;
for (const document of [fill("<root>", "<a/>", "</root>"), fill("<root>", "x<a/>", "</root>"), fill("<root ", "a=''", "/>"),
    fill("", "<a>", ""), fill("<root><vec>", "<a/>", "</vec></root>"), fill("<root><s>", "&#9;", "</s></root>")]) {
    const n = call({ ...xmlLimit, document });
    assert.equal(n < 0, document.startsWith("<a>"), document.slice(0, 30));
}
assert.ok(call({ ...xmlLimit, document: "<root/>".padEnd(1 << 20) }) > 0);
assert.ok(call({ ...xmlLimit, document: "<root/>".padEnd((1 << 20) + 1) }) < 0);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
const largest = await readArchiveJson(wasm, model, withVec(READ), { templates: skeleton.templates, tolerate: true });
assert.equal(largest.ascii.split("\n").filter(l => l === `\t\t\t${READ - 1}\t0`).length, 1);
await assert.rejects(readArchiveJson(wasm, model, withVec(READ + 1), { tolerate: true }), /too many values/);
await assert.rejects(readArchiveJson(wasm, model, padded(withVec(10), (1 << 20) + 1), { tolerate: true }), /over 1 MiB/);
const stream = binaryCases.get("base");
const oversize = n => { const b = new Uint8Array(n); b.set(stream.doc); return b; };
await assert.rejects(readArchiveBinary(wasm, model, oversize(1 << 20), stream.options), /bytes follow/);
await assert.rejects(readArchiveBinary(wasm, model, oversize((1 << 20) + 1), stream.options), RangeError);
assert.ok(call({ templates: stream.options.templates, externals: stream.options.externals, bytes: Buffer.from(oversize(1 << 20)).toString("hex") }) < 0);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
await assert.rejects(readArchiveJson(wasm, model, "{}", { templates: [99] }), /missing object/);
await assert.rejects(readArchiveJson(wasm, model, "{}", { externals: [[-1, 3]] }), RangeError);
console.log(`archive-in: ${reads} reads, ${cases.size - reads} rejections; XML: ${xmlReads} reads, ${xmlCases.size - xmlReads} rejections; binary: ${binaryReads} reads, ${binaryCases.size - binaryReads + damaged.length} rejections; ${raw.memory.buffer.byteLength / 2 ** 20} MiB`);
