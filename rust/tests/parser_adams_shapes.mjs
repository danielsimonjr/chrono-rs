// Replay rust/tests/parser-adams-shapes.csv (src/tests/rust/parser-adams-shapes.sh) through
// adamsShapes in Wasm: the visual shapes, list lengths, lookups, PrintReport and console text
// of the compiled ChParserAdams. Numbers agree to 1e-11; a rotation is compared up to the
// sign of its quaternion, as in the native test.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { adamsShapes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const data = name => readFile(new URL(`../../data/testing/joints/adams_models/test_${name}.adm`, import.meta.url), "utf8");
const rows = (await fixture("parser-adams-shapes.csv")).split("\n").filter(Boolean);
const deck = await fixture("parser-adams-shapes.adm");
const cases = [];
for (const stem of ["Revolute", "Spherical"]) for (const n of [1, 2]) cases.push([await data(`${stem}_Case0${n}`), ""]);
for (const stem of ["Prismatic", "Cylindrical", "Universal"]) for (const n of [1, 2, 3]) cases.push([await data(`${stem}_Case0${n}`), ""]);
cases.push([deck, "verbose,1\n"], [deck, "visualization,none\n"]);
const parse = line => {
    const comma = line.indexOf(",");
    const kind = line.slice(0, comma), rest = line.slice(comma + 1);
    if (kind === "report" || kind === "console") return [kind, rest];
    if (kind === "getbody" || kind === "getjoint") return [kind, rest.slice(0, rest.lastIndexOf(",")), Number(rest.slice(rest.lastIndexOf(",") + 1))];
    return [kind, ...rest.split(",").map(Number)];
};
let largest = 0;
const compare = (mine, want) => {
    assert.equal(mine.length, want.length);
    mine.forEach((a, i) => {
        const b = want[i];
        if (b[0] !== "shape") return assert.deepEqual(a, b);
        assert.deepEqual(a.slice(0, 3), b.slice(0, 3));
        const error = sign => Math.max(...a.slice(3).map((x, k) => Math.abs((k >= 6 ? sign * x : x) - b[3 + k])));
        const e = Math.min(error(1), error(-1));
        assert.ok(e <= 1e-11, `${a} vs ${b}`);
        largest = Math.max(largest, e);
    });
};
for (const [i, [text, settings]] of cases.entries()) {
    const want = rows.filter(r => r.startsWith(`${i},`)).map(r => parse(r.slice(String(i).length + 1)));
    const names = want.filter(r => r[0] === "getbody").map(r => `get,${r[1]}\n`).join("");
    const mine = await adamsShapes(module, text, `${settings}quirks,1\nshapes\nlists\n${names}report\nconsole`);
    compare(mine, want);
    // The replay fails for a moved shape or another list length.
    const changed = want.map(r => [...r]);
    const at = changed.findIndex(r => r[0] === "shape" || r[0] === "lists");
    changed[at][changed[at][0] === "lists" ? 1 : 4] += 1e-6;
    assert.throws(() => compare(mine, changed));
}
console.log(`${rows.length} rows, largest error ${largest}`);
// Documented placement: the box starts at its corner and the lists hold every item.
const doc = await adamsShapes(module, deck, "shapes\nlists");
const box = doc.find(r => r[0] === "shape" && r[2] === 2);
assert.ok(Math.abs(box[6] - 2) < 1e-14 && Math.abs(box[7] - 0.1) < 1e-14 && Math.abs(box[8] - 0.2) < 1e-14);
assert.deepEqual(doc.at(-1), ["lists", 2, 1]);
// A valid program that prints nothing gives no rows, not a refusal.
assert.deepEqual(await adamsShapes(module, deck, "verbose,1"), []);
// A COR box: drawn and not reported by default, two unexpected tokens with compiled quirks.
const cor = await data("Prismatic_Case02");
assert.equal((await adamsShapes(module, cor, "console")).length, 0);
assert.equal((await adamsShapes(module, cor, "quirks,1\nconsole")).length, 2);
for (const bad of ["visualization,all", "get", "nothing"]) {
    await assert.rejects(() => adamsShapes(module, deck, bad));
}
await assert.rejects(() => adamsShapes(module, "ADAMS/View model name: x\nEND\n", "shapes"));
// Memory: a 4 MiB deck of drawn records stays below 96 MiB of Wasm memory; one byte more
// is refused, and so is an output above 8 MiB.
{
    const end = deck.lastIndexOf("END");
    let extra = "";
    let n = 0;
    while (extra.length < 4 * 1024 * 1024 - deck.length - 400) {
        extra += `GRAPHICS/9${String(n++).padStart(6, "0")}\n, CYLINDER\n, CM = 0204\n, LENGTH = .4\n, RADIUS = 0.1\n`;
    }
    const pad = 4 * 1024 * 1024 - deck.length - extra.length - 2;
    const text = deck.slice(0, end) + extra + `!${"x".repeat(pad)}\n` + deck.slice(end);
    assert.equal(text.length, 4 * 1024 * 1024);
    const run = input => {
        const raw = new WebAssembly.Instance(module, {}).exports;
        const bytes = new TextEncoder().encode(input);
        const ptr = raw.input_buffer(bytes.length);
        assert.notEqual(ptr, 0);
        new Uint8Array(raw.memory.buffer, ptr, bytes.length).set(bytes);
        const size = raw.adams_shapes();
        assert.ok(raw.memory.buffer.byteLength < 96 * 1024 * 1024, `${raw.memory.buffer.byteLength}`);
        return size;
    };
    assert.ok(run(`lists\nreport\ndeck\n${text}`) > 0);
    assert.equal(run(`shapes\ndeck\n${text}`), -1);
    assert.equal(run(`lists\ndeck\n${text}!`), -1);
    // The raw export takes a program of 1 MiB with the largest deck and refuses one byte more.
    const exact = "visualization,none\n".repeat(5) + Array(174747).fill("lists").join("\n");
    assert.equal(exact.length, 1 << 20);
    assert.ok(run(`${exact}\ndeck\n${text}`) > 0);
    assert.equal(run(`${Array(174763).fill("lists").join("\n")}\ndeck\n${text}`), -1);
}
console.log("ADAMS shapes, lists and report checks passed");
