// Replay standalone ChArchiveOutXML values through Wasm. The generator can pass a fresh
// C++ fixture directory and a directory for an independent C++ reload.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import {
    jsonArchiveToXml, loadMathArchive, writeMathArchive, xmlArchiveToJson,
} from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [input, output] = process.argv.slice(3);
const read = name => readFile(input ? join(input, name) : new URL(name, import.meta.url), "utf8");
const local = name => readFile(new URL(name, import.meta.url), "utf8");
const csv = await read(input ? "cpp.csv" : "archive-xml.csv");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 12);
const KINDS = ["vector", "quaternion", "frame", "movingFrame", "vector2", "coordsys"];

for (const [i, row] of rows.entries()) {
    const path = `archive-xml-${i}.xml`;
    const xml = await read(path);
    const record = await loadMathArchive(module, await xmlArchiveToJson(module, xml));
    // The ChArchiveOutJSON stream of the same scene holds exactly the same numbers.
    const reference = await loadMathArchive(module, await local(`archive-math-${i}.json`));
    assert.equal(record.kind, KINDS[row[1]]);
    assert.equal(record.name, i === 3 ? "tool_frame" : reference.name);
    assert.deepEqual({ ...record, name: "" }, { ...reference, name: "" });

    const json = await writeMathArchive(module, record.name, record.kind, record.value);
    const rewritten = await jsonArchiveToXml(module, json);
    assert.deepEqual(await loadMathArchive(module, await xmlArchiveToJson(module, rewritten)), record);
    assert.equal(await jsonArchiveToXml(module, await xmlArchiveToJson(module, rewritten)), rewritten);
    if (output) await writeFile(join(output, path), rewritten);
}

// Hostile or damaged input is rejected as a whole.
const xml = await local("archive-xml-7.xml");
for (const bad of [xml.slice(0, xml.length >> 1), xml.replace("</motion>", "</moton>"),
    xml.replace("<m_csys_dt>", "<m_csys_dtdt>"), "<a>&bogus;</a>", "<!DOCTYPE a><a>1</a>"]) {
    await assert.rejects(xmlArchiveToJson(module, bad), RangeError);
}
// ChArchiveInXML reads only the four attributes that it writes: 300,000 other attributes (3.3 MiB) are read past
// and ignored, and the four known ones are read.
{
    const many = Array.from({ length: 300000 }, (_, i) => ` a${i}=""`).join("");
    assert.ok(many.length < 4 << 20);
    assert.deepEqual(JSON.parse(await xmlArchiveToJson(module, `<a _type="T"${many}></a>`)), { a: { _type: "T" } });
    assert.deepEqual(JSON.parse(await xmlArchiveToJson(module, '<a foo="1"></a>')), { a: "" });
    await assert.rejects(xmlArchiveToJson(module, '<a foo="1" foo="2"></a>'), RangeError);
    const four = JSON.parse(await xmlArchiveToJson(module, '<a _type="T" _object_ID="1" _reference_ID="2" _external_ID="3"></a>'));
    assert.deepEqual(four.a, { _type: "T", _object_ID: 1, _reference_ID: 2, _external_ID: 3 });
}
// A member name with a space is not an XML name.
await assert.rejects(jsonArchiveToXml(module, await local("archive-math-3.json")), RangeError);
// A container of containers writes nested elements named by index, as ChArchiveOutXML does.
const grid = await jsonArchiveToXml(module, '{"root":{"grid":[[1],[2,3],[]]}}');
assert.equal(grid, "<root>\n\t<grid>\n\t\t<0>\n\t\t\t<0>1</0>\n\t\t</0>\n\t\t<1>\n\t\t\t<0>2</0>\n\t\t\t<1>3</1>\n\t\t</1>\n\t\t<2>\n\t\t</2>\n\t</grid>\n</root>\n");
assert.equal(await xmlArchiveToJson(module, grid), '{"root":{"grid":[[1.0],[2.0,3.0],[]]}}');
console.log("archive-xml: 12 values, largest difference 0");
