// ChArchiveIn and ChArchiveInJSON through Wasm against archive-in.csv
// (src/tests/rust/archive-in.sh): the ChArchiveOutASCII text of each document read,
// the rejection messages, the reader state, and the input limits.
// Usage: node rust/tests/archive_in.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { readArchiveJson, archiveAscii } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const csv = readFileSync(new URL("archive-in.csv", import.meta.url), "utf8").trim().split("\n");
const skeleton = JSON.parse(readFileSync(new URL("archive-in.json", import.meta.url), "utf8"));
const model = { objects: skeleton.objects, root: skeleton.root };
const head = (line, n) => { const f = line.split(","); return [...f.slice(0, n - 1), f.slice(n - 1).join(",")]; };

const cases = new Map();
for (const line of csv) {
    if (line.startsWith("binary,")) continue;
    const [kind, name] = line.split(",", 2);
    if (kind === "doc") cases.set(name, { doc: head(line, 3)[2].replaceAll("\t", ","), result: [] });
    const c = cases.get(name);
    if (kind === "set") {
        const f = head(line, 7);
        c.options = {
            templates: skeleton.templates, tolerate: f[2] === "1", useVersions: f[3] === "1",
            clusterClassVersions: f[4] === "1", rebindOnConflict: f[5] === "1",
            externals: f[6] ? f[6].split(";").map(e => { const [id, l] = e.split("="); return [Number(id), skeleton.externals[l]]; }) : [],
        };
    } else if (kind === "result") c.result.push(head(line, 4)[3]);
    else if (kind === "reject") c.reject = head(line, 3)[2];
    else if (kind === "state") c.state = line.split(",").slice(2);
}
assert.equal(cases.size, 117);
let reads = 0;
for (const [name, c] of cases) {
    if (c.reject !== undefined) {
        await assert.rejects(readArchiveJson(wasm, model, c.doc, c.options), e => {
            assert.ok(e instanceof RangeError, name);
            if (name !== "syntax" && name !== "duplicate-root") assert.equal(e.message, c.reject, name);
            return true;
        });
        continue;
    }
    const got = await readArchiveJson(wasm, model, c.doc, c.options);
    assert.equal(got.ascii, c.result.map(l => l + "\n").join(""), name);
    assert.deepEqual([+got.canTolerate, +got.tolerate, got.counter], [+c.state[0], +c.state[1], +c.state[3]], name);
    const want = new Map(c.state[4] ? c.state[4].split(";").map(e => e.split("=")) : []);
    assert.equal(got.versions.length, want.size, name);
    for (const [cls, v] of got.versions) if (v !== null) assert.equal(String(v), want.get(cls), name);
    reads++;
}
assert.equal(reads, 56);
// The tolerance of ChArchiveInBinary: it cannot tolerate missing tokens.
const bin = csv.find(l => l.startsWith("binary,")).split(",")[1];
const asBinary = await readArchiveJson(wasm, model, cases.get("base").doc, { ...cases.get("base").options, binary: true, tolerate: true });
assert.deepEqual([+asBinary.canTolerate, asBinary.tolerate], [+bin, false]);
// A read that is not tolerated leaves nothing behind: the next read starts from the model.
assert.equal(await archiveAscii(wasm, model), cases.get("no-root-tolerant").result.map(l => l + "\n").join(""));

// Limits on one instance: a vector item for each value of the model budget (2^20 values)
// and the 8 MiB ASCII text; the input is at most 4 MiB. The memory stays below 96 MiB.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const call = options => {
    const bytes = new TextEncoder().encode(JSON.stringify({ model, options: { templates: skeleton.templates, tolerate: true, ...options } }));
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.archive_model_run(4);
};
// A document of exactly n bytes: a vector of zeros padded with spaces.
const sized = n => { const items = Math.floor((n - 19) / 2); const t = `{"root":{"vec":[${"0,".repeat(items - 1)}0]}}`; return t.replace("{", "{" + " ".repeat(n - t.length)); };
assert.equal(sized(1 << 20).length, 1 << 20);
assert.ok(call({ document: sized(1 << 20) }) > 500_000 * 9);
assert.ok(call({ document: sized((1 << 20) + 1) }) < 0);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
const big = await readArchiveJson(wasm, model, sized(1 << 20), { templates: skeleton.templates, tolerate: true });
assert.equal(big.ascii.split("\n").filter(l => l === "\t\t\t524277\t0").length, 1);
await assert.rejects(readArchiveJson(wasm, model, sized((1 << 20) + 1), { tolerate: true }), /over 1 MiB/);
await assert.rejects(readArchiveJson(wasm, model, "{}", { templates: [99] }), /missing object/);
await assert.rejects(readArchiveJson(wasm, model, "{}", { externals: [[-1, 3]] }), RangeError);
console.log(`archive-in: ${reads} reads, ${cases.size - reads} rejections`);
