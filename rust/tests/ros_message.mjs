// core::Schema, ChROSMessage and ChROSMessageView through Wasm against ros-message.csv
// (src/tests/rust/ros-message.sh): every blob, message, value and exception text, the
// refused schemas, and the largest inputs and results with the Wasm memory they take.
// Usage: node rust/tests/ros_message.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { rosSchema, rosMessageBuild, rosMessageRead } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const csv = readFileSync(new URL("ros-message.csv", import.meta.url), "utf8").trimEnd().split("\n").map(l => l.split(","));
const rows = kind => csv.filter(r => r[0] === kind);
const text = s => s.replaceAll(",", "\t").replaceAll("\n", "|");
// A CDR error of C++ also has the byte position: only its start is compared.
const same = (got, want, at) => {
    const cdr = /^CDR error: (input truncated|unsupported CDR encapsulation|malformed CDR string)/.exec(want);
    assert.equal(text(got), cdr ? cdr[0] : want, at);
};
const failure = async promise => {
    try { return { value: await promise }; } catch (e) {
        assert.ok(e instanceof RangeError, e.stack);
        return { error: e.message };
    }
};
const types = s => s === "" ? [] : s.split("/").map(t => {
    const [name, ...fields] = t.split(";");
    return { name, fields: fields.map(f => {
        const [name, ...n] = f.split(" ");
        const [kind, arrayKind, arraySize, nestedType] = n.map(Number);
        return { name, kind, arrayKind, arraySize, nestedType };
    }) };
});

const schemas = {};
for (const [, name, description, root, want] of rows("schema")) {
    const { value, error } = await failure(rosSchema(wasm, { types: types(description), root: +root }));
    if (error) same(error, want, name);
    else {
        assert.equal(value.blob, want, name);
        // The listed types, with the names of the kinds, describe the same schema.
        assert.deepEqual(await rosSchema(wasm, { types: value.types, root: value.root }), value);
        assert.equal(text(value.text), rows("text").find(r => r[1] === name)[2], name);
        schemas[name] = value;
    }
}
assert.equal(Object.keys(schemas).length, rows("text").length);
for (const [, , blob, want] of rows("blob")) {
    const { value, error } = await failure(rosSchema(wasm, { blob }));
    if (error) same(error, want, blob);
    else assert.equal(value.blob === blob ? "ok" : "changed", want, blob);
}

const setter = c => {
    const [name, path, ...v] = c.split(" ");
    if (name === "bool") return [name, path, v[0] === "1"];
    if (name === "double" || name === "time") return [name, path, v[0] === "inf" ? Infinity : Number(v[0])];
    if (name === "int" || name === "uint") return [name, path, BigInt(v[0])];
    if (name === "strings") return [name, path, v[0] === "-" ? [] : v[0].split("/")];
    if (name === "blob" || name === "blobcopy") return ["blob", path, +v[0], v[1] ?? ""];
    return path === undefined ? [name] : [name, path, ...v];
};
let failed = 0;
for (const [, name, type, calls, want] of rows("build")) {
    const list = calls === "" ? [] : calls.split(";").map(setter);
    const errors = rows("fail").filter(r => r[1] === name).map(r => [+r[2], r[3]]);
    const { value, error } = await failure(rosMessageBuild(wasm, schemas[type], list, { collect: true }));
    if (error) same(error, want, name);
    else {
        assert.equal(value.bytes, want, name);
        assert.deepEqual(value.errors.map(([i, e]) => [i, text(e)]), errors, name);
    }
    if (errors.length > 0) {
        const first = await failure(rosMessageBuild(wasm, schemas[type], list));
        assert.equal(text(first.error), errors[0][1], name);
    }
    failed += errors.length;
}

let values = 0;
for (const [, name, type, bytes, calls] of rows("read")) {
    const list = calls.split(";").map(c => {
        const [name, path, index] = c.split(" ");
        return path === undefined ? [name] : index === undefined ? [name, path] : [name, path, +index];
    });
    const got = await rosMessageRead(wasm, schemas[type], bytes, list, { collect: true });
    const want = rows("got").filter(r => r[1] === name);
    assert.equal(got.length, want.length);
    list.forEach(([call], i) => {
        const at = `${name} ${calls.split(";")[i]}`, v = got[i], w = want[i][3];
        if (v?.error !== undefined) return same(v.error, w, at);
        if (call === "double" || call === "time") assert.equal(v, Number(w), at);
        else assert.equal(call === "bool" ? String(+v) : call === "strings" ? v.join("/") : call === "message" ? "in" :
            call === "up" ? "out" : call === "blob" ? `${v.count} ${v.elementSize} ${v.bytes}` : String(v), w, at);
        values++;
    });
}
await assert.rejects(rosMessageRead(wasm, schemas.time, "00010000", [["int", "sec"]]), /CDR error: input truncated/);

// A type that the handlers use, a value of NaN, and the errors of the call lists.
const header = await rosSchema(wasm, { type: "std_msgs/msg/Header" });
const built = await rosMessageBuild(wasm, header, [["time", "stamp", 1.5], ["string", "frame_id", "map"]]);
assert.deepEqual(await rosMessageRead(wasm, header, built.bytes, [["time", "stamp"], ["string", "frame_id"]]), [1.5, "map"]);
const x = await rosSchema(wasm, { types: [{ name: "X", fields: [{ name: "x", kind: "float64" }] }] });
for (const [v, w] of [[NaN, "NaN"], [Infinity, "Infinity"], [-Infinity, "-Infinity"], [-0, 0]])
    assert.deepEqual(await rosMessageRead(wasm, x, (await rosMessageBuild(wasm, x, [["double", "x", v]])).bytes, [["double", "x"]]), [w]);
await assert.rejects(rosSchema(wasm, { type: "none/msg/None" }), /no type/);
await assert.rejects(rosSchema(wasm, { types: [{ name: "X", fields: [{ name: "x", kind: "float" }] }] }), /unknown field kind/);
await assert.rejects(rosSchema(wasm, { types: [{ name: "X", fields: [{ name: "x", kind: 17 }] }] }), /invalid field kind 17/);
await assert.rejects(rosMessageBuild(wasm, x, [["up"]]), /unknown call up/);
await assert.rejects(rosMessageBuild(wasm, x, [["float", "x", 1]]), /unknown call/);
await assert.rejects(rosMessageBuild(wasm, x, [["double", "x"]]), /no value/);
await assert.rejects(rosMessageRead(wasm, x, "00010000", [["up"]]), /up leaves/);

// Limits, on one instance so that its memory shows the largest use.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const run = (op, input) => {
    const bytes = new TextEncoder().encode(typeof input === "string" ? input : JSON.stringify(input));
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    const n = raw.ros_message_run(op);
    return n < 0 ? new TextDecoder().decode(new Uint8Array(raw.memory.buffer, raw.diagnostic_buffer() >>> 0, -n)) : n;
};
const limit = 1 << 20;
const pad = (input, n) => { const s = JSON.stringify(input); return s + " ".repeat(n - s.length); };
const one = (kind, arrayKind, arraySize = 0, more = []) =>
    ({ types: [{ name: "A", fields: [{ name: "x", kind, arrayKind, arraySize, nestedType: kind === "message" ? 1 : -1 }] }, ...more] });
assert.ok(run(1, pad({ schema: one("uint8", 0), calls: [] }, limit)) > 0);
assert.match(run(1, pad({ schema: one("uint8", 0), calls: [] }, limit + 1)), /at most 1 MiB/);
// A message of 4 MiB with its header, and one byte more.
assert.ok(run(1, { schema: one("uint8", 1, (4 << 20) - 4), calls: [] }) > 8 << 20);
assert.match(run(1, { schema: one("uint8", 1, (4 << 20) - 3), calls: [] }), /more than 4194304 bytes/);
assert.match(run(1, { schema: one("float64", 1, 4294967295), calls: [] }), /more than 4194304 bytes/);
// A type that holds itself, and messages without a field.
const itself = { types: [{ name: "A", fields: [{ name: "x", kind: "message", nestedType: 0 }] }] };
assert.match(run(1, { schema: itself, calls: [] }), /nest deeper/);
assert.match(run(1, { schema: one("message", 1, 4294967295, [{ name: "B", fields: [] }]), calls: [] }), /without data/);
// Lists of the smallest calls that fill the input.
const fill = (start, item, end) => {
    const n = Math.floor((limit - start.length - end.length) / (item.length + 1));
    return start + Array(n).fill(item).join(",") + end;
};
const inner = [{ name: "B", fields: [{ name: "v", kind: "uint8" }] }];
const nested = JSON.stringify(one("message", 3, 0, inner));
assert.ok(run(1, fill(`{"schema":${nested},"calls":[`, '["append","x"],["int","v",1],["up"]', "]}")) > 0);
assert.ok(run(1, fill(`{"schema":${nested},"collect":true,"calls":[`, '["int","v",1]', "]}")) !== 0);
run(1, fill(`{"schema":${nested},"calls":[`, "[]", "]}"));
run(0, fill('{"types":[{"name":"A","fields":[', '{"name":"x","kind":1}', "]}]}"));
// A blob read again and again: results of at most 8 MiB, and bounded work.
const blob = "00010000" + "00000300" + "ab".repeat(196608);
const reads = n => ({ schema: one("uint8", 3), bytes: blob, calls: Array(n).fill(["blob", "x"]) });
assert.ok(run(2, reads(21)) > 8_000_000);
assert.match(run(2, reads(22)), /result is too large/);
const counts = n => ({ schema: one("uint8", 3), bytes: blob, calls: Array(n).fill(["count", "x"]) });
const most = Math.floor((1 << 28) / (196616 + 4096));
assert.ok(run(2, counts(most)) > 0);
assert.match(run(2, counts(most + 1)), /too many calls/);
// Names: a nested type name of 200 kB printed for 41 fields, then for 42.
const long = "N".repeat(200000);
const names = n => ({ types: [{ name: "A", fields: Array.from({ length: n }, (_, i) => ({ name: `f${i}`, kind: "message", nestedType: 1 })) }, { name: long, fields: [] }] });
assert.ok(run(0, names(41)) > 8_000_000);
assert.match(run(0, names(42)), /too large/);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
console.log(`ros message: ${rows("blob").length} blobs, ${failed} failures, ${values} values, ${raw.memory.buffer.byteLength >> 20} MiB`);
