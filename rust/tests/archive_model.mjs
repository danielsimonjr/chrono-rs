// The generic archive of chrono/serialization through Wasm against archive-model.csv
// (src/tests/rust/archive-model.sh): ChArchiveOutASCII text exactly, ChObjectExplorer
// results, ChArchivePointerMap and ChArchiveSetUniqueTags, and the input limits.
// Usage: node rust/tests/archive_model.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { archiveAscii, exploreArchive, archivePointerMap, archiveUniqueTags } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const csv = readFileSync(new URL("archive-model.csv", import.meta.url), "utf8").trim().split("\n");
const model = JSON.parse(readFileSync(new URL("archive-model.json", import.meta.url), "utf8"));
const split = (line, n) => { const f = line.split(","); return n ? [...f.slice(0, n - 1), f.slice(n - 1).join(",")] : f; };
const text = c => csv.filter(l => l.startsWith(`ascii,${c},`)).map(l => split(l, 4)[3] + "\n").join("");
const label = l => model.objects.findIndex(o => o.containerName === l);

const cases = {
    default: {}, versions: { useVersions: true }, "versions-unclustered": { useVersions: true, clusterClassVersions: false },
    suppress: { suppressNames: true }, "cut-all": { cutAllPointers: true },
    "cut-shallow": { cutShallowPointers: true, emptyShallowContainers: true },
    "cut-some": { cutPointers: [label("leafB"), label("free")] }, external: { externalPointers: [[label("leafA"), 77]] },
    gettag: { useGetTagAsId: true, compiledQuirks: true },
};
let lines = 0;
for (const [c, options] of Object.entries(cases)) {
    const want = text(c);
    assert.equal(await archiveAscii(wasm, model, options), want, c);
    lines += want.split("\n").length - 1;
}
const noNull = structuredClone(model);
noNull.objects[noNull.root].members = noNull.objects[noNull.root].members.filter(m => m.name !== "nul");
assert.equal(await archiveAscii(wasm, noNull, { externalTags: [12, 7] }), text("external-tags"));
await assert.rejects(archiveAscii(wasm, model, { externalTags: [12], compiledQuirks: true }), RangeError);
assert.equal(await archiveAscii(wasm, model, { externalTags: [12345] }), text("default"));
assert.match(await archiveAscii(wasm, model, { useGetTagAsId: true }), /\tsp-> \[Leaf\] \(registered type\)  ID=-7\n/);

// ChObjectExplorer with the compiled quirks.
const fetches = csv.filter(l => l.startsWith("fetch,")).map(l => split(l));
const queries = [...new Set(fetches.map(f => `${f[1]}\u0000${f[2]}`))].map(k => k.split("\u0000"));
for (const [path, flags] of queries) {
    const want = fetches.filter(f => f[1] === path && f[2] === flags).map(f => f.slice(3));
    const options = { useWildcards: flags[0] === "1", useUserNames: flags[1] === "1", compiledQuirks: true };
    if (want[0][0] === "crash") {
        await assert.rejects(exploreArchive(wasm, model, path, options), RangeError);
        assert.ok(Array.isArray(await exploreArchive(wasm, model, path, { ...options, compiledQuirks: false })));
    } else if (want[0][0] === "value") {
        const got = await exploreArchive(wasm, model, path, { ...options, mode: "value" });
        assert.equal(got === null ? "0" : "1", want[0][1], path);
        if (got !== null) assert.equal(got, Number(want[0][2]), path);
    } else {
        const got = await exploreArchive(wasm, model, path, options);
        assert.equal(got.length, Number(want.at(-1)[1]), path);
        got.forEach((r, k) => {
            const w = want[k];
            assert.deepEqual([r.name, r.type, +r.isArray, +r.isClass, +r.isPointer], [w[1], w[2], +w[3], +w[4], +w[5]], path);
            const v = w.slice(6).join(",");
            if (typeof r.value === "number") assert.equal(r.type === "f" ? Math.fround(r.value) : r.value, r.type === "f" ? Math.fround(Number(v)) : Number(v), path);
            else if (typeof r.value === "string") assert.equal(r.value, v, path);
        });
    }
}
const all = await exploreArchive(wasm, model, "*");
assert.equal(all.length, 30);
assert.ok(all.some(r => r.name === "b") && !all.some(r => r.name === "1"));
assert.equal(await exploreArchive(wasm, model, "_", { mode: "isObject" }), true);
assert.equal(await exploreArchive(wasm, model, "_", { mode: "isObject", value: { kind: "double", value: 0 } }), false);

// Pointer map and unique tags.
const pm = await archivePointerMap(wasm, model);
assert.deepEqual(pm.idToObject.map(([t, o]) => `${t},${model.objects[o].containerName}`),
    csv.filter(l => l.startsWith("pointermap,byref,") && !l.includes(",count,")).map(l => l.split(",").slice(2).join(",")));
assert.equal(pm.shared.length, 2);
const pv = await archivePointerMap(wasm, model, { processObjectsByValue: true });
assert.equal(pv.idToObject.length, csv.filter(l => l.startsWith("pointermap,byval,")).length);
for (const mode of [0, 1, 2]) {
    const got = await archiveUniqueTags(wasm, model, { startingId: 100, skipAlreadyTagged: mode === 1,
        processObjectsByValue: mode !== 2, compiledQuirks: true });
    for (const [, , who, tag] of csv.filter(l => l.startsWith(`tags,${mode},`)).map(l => l.split(","))) {
        assert.equal(String(who === "next" ? got.next : got.tags[label(who)]), tag, `${mode} ${who}`);
    }
}
const documented = await archiveUniqueTags(wasm, model, { startingId: 100, skipAlreadyTagged: false, processObjectsByValue: false });
assert.deepEqual([label("leafA"), label("leafB"), label("free"), label("shallowLeaf")].map(i => documented.tags[i]), [100, 101, 102, 103]);

// The nine getter and setter pairs (FunGetSet of ChArchive.h:1044-1052) write nothing.
{
    const kinds = ["bool", "int", "double", "float", "char", "unsigned", "string", "unsigned_long", "unsigned_long_long"];
    const holder = members => ({ objects: [{ type: "H", members }], root: 0 });
    const plain = [{ name: "a", kind: "int", value: 1 }, { name: "z", kind: "double", value: 2.5 }];
    const pairs = [plain[0], ...kinds.map((type, k) => ({ name: `g${k}`, kind: "getset", type })), plain[1]];
    assert.equal(await archiveAscii(wasm, holder(pairs)), await archiveAscii(wasm, holder(plain)));
    assert.equal(await archiveAscii(wasm, holder(pairs)), "root  [H] \n\ta\t1\n\tz\t2.5\n");
    await assert.rejects(archiveAscii(wasm, holder([{ name: "g", kind: "getset", type: "long" }])), /unknown getter/);
}
// Refusals and limits: a missing object, unknown options, 4 MiB of input and the Wasm memory.
await assert.rejects(archiveAscii(wasm, { objects: [], root: 0 }), RangeError);
await assert.rejects(archiveAscii(wasm, model, { cutPointers: [99] }), RangeError);
await assert.rejects(archiveAscii(wasm, model, { useVersions: 1 }), RangeError);
await assert.rejects(exploreArchive(wasm, model, "x", { mode: "nope" }), RangeError);
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const call = (input, kind = 0) => {
    const bytes = new TextEncoder().encode(JSON.stringify(input));
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.archive_model_run(kind);
};
const filler = n => ({ model: { objects: [{ type: "x".repeat(n), members: [] }], root: 0 }, options: {} });
const base = JSON.stringify(filler(0)).length;
assert.ok(call(filler((4 << 20) - base)) > (4 << 20) - base);
assert.ok(call(filler((4 << 20) - base + 1)) < 0);
// A model that repeats one object by value writes the 8 MiB of text that one call allows, then stops.
const levels = [{ type: "L", members: [{ name: "x", kind: "double", value: 1 }] }];
for (let k = 0; k < 6; ++k) levels.push({ type: "L", members: Array.from({ length: 64 }, (_, i) => ({ name: String(i), kind: "object", value: k })) });
assert.ok(call({ model: { objects: levels, root: levels.length - 1 }, options: {} }) < 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 1024 * 1024, `${raw.memory.buffer.byteLength} bytes`);
console.log(`archive model: ${lines} ASCII lines, ${queries.length} searches`);
