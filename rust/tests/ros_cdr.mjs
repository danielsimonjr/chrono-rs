// core::CdrWriter and core::CdrReader through Wasm against ros-cdr.csv
// (src/tests/rust/ros-cdr.sh): the streams byte for byte, the values, positions and
// remaining counts read back, the truncated and malformed streams, and the input limit.
// Usage: node rust/tests/ros_cdr.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { rosCdrWrite, rosCdrRead } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(readFileSync(process.argv[2]));
const csv = readFileSync(new URL("ros-cdr.csv", import.meta.url), "utf8").trim().split("\n").map(l => l.split(","));
const fields = [["bool", true], ["i16", -2], ["u8", 200], ["u64", "18446744073709551615"], ["i8", -7], ["u16", 65535],
    ["i32", -123456789], ["u32", 4000000000], ["i64", "-9223372036854775808"], ["f32", 0.1], ["f64", -1 / 3],
    ["string", "hi"], ["bytes", "090807"], ["blob", "0908"], ["align", 8], ["string", ""], ["bool", false]];
const types = fields.map(([t]) => t === "bytes" ? ["bytes", 3] : t === "align" ? ["align", 8] : [t]);
const show = (t, v) => t === "bool" ? String(+v) : t === "string" ? Buffer.from(v).toString("hex") : t === "align" ? "8" : String(v);
let checked = 0;
for (const [name, encapsulation] of [["all", true], ["bare", false]]) {
    const want = csv.find(r => r[0] === "write" && r[1] === name);
    const out = await rosCdrWrite(wasm, fields, { encapsulation });
    assert.deepEqual([String(out.bytesWritten), out.bytes], [want[2], want[3]], name);
    const got = await rosCdrRead(wasm, out.bytes, types, { encapsulation });
    const rows = csv.filter(r => r[0] === "read" && r[1] === name);
    got.forEach((g, k) => {
        const [, , , type, value, position, remaining] = rows[k];
        if (type === "f32") assert.equal(Math.fround(g.value), Math.fround(Number(value)));
        else if (type === "f64") assert.equal(g.value, Number(value));
        else assert.equal(show(type, g.value), value, `${name} ${k}`);
        assert.deepEqual([g.position, g.remaining], [+position, +remaining], `${name} ${k}`);
        checked++;
    });
}
const all = csv.find(r => r[0] === "write" && r[1] === "all")[3];
const skip = csv.find(r => r[0] === "read" && r[1] === "skip");
const s = await rosCdrRead(wasm, all, [["skip", 3]]);
assert.deepEqual([s[0].position, s[0].remaining], [+skip[5], +skip[6]]);
for (const r of csv.filter(r => r[0] === "error" && r[1] === "truncated")) {
    const n = +r[2];
    await assert.rejects(rosCdrRead(wasm, all.slice(0, 2 * n), types), e => e instanceof RangeError && e.message === "short");
}
await assert.rejects(rosCdrRead(wasm, "0000" + all.slice(4), types), /encapsulation/);
await assert.rejects(rosCdrRead(wasm, "00010000020000006162", [["string"]]), /string/);
assert.equal((await rosCdrRead(wasm, "0001000000000000", [["string"]]))[0].value, "");
// ReadString keeps a NUL inside and bytes that are not UTF-8 (ChROSCdr.cpp:226).
assert.equal((await rosCdrRead(wasm, "0001000004000000610062" + "00", [["string"]]))[0].value, "a\u0000b");
assert.deepEqual(await rosCdrRead(wasm, "0001000002000000ff00", [["stringBytes"]]), [{ value: "ff", position: 10, remaining: 0 }]);
await assert.rejects(rosCdrRead(wasm, "0001000002000000ff00", [["string"]]), /string/);
await assert.rejects(rosCdrWrite(wasm, [["string", "a\u0000"]]), /string/);
await assert.rejects(rosCdrWrite(wasm, [["u8", 256]]), /out of range/);
// The largest input, 2 MiB: a blob in hexadecimal; one byte more is refused.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const call = (input, op) => {
    const bytes = new TextEncoder().encode(JSON.stringify(input));
    const at = raw.input_buffer(bytes.length) >>> 0;
    new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    return raw.ros_cdr_run(op);
};
const pad = JSON.stringify({ fields: [["blob", ""]] }).length;
const blob = "ab".repeat(((2 << 20) - pad) >> 1);
assert.ok(call({ fields: [["blob", blob]] }, 0) > blob.length);
assert.ok(call({ fields: [["blob", blob + "ab"]] }, 0) < 0);
// The lists that take the most memory: the shortest fields, and the smallest JSON objects.
const bytes = "00".repeat(400000), room = (2 << 20) - bytes.length - 60;
const many = field => Array(Math.floor(room / (JSON.stringify(field).length + 1))).fill(field);
assert.ok(call({ encapsulation: false, bytes, fields: many(["u8"]) }, 1) < 0);
assert.ok(call({ fields: many({ "": 0 }) }, 0) < 0);
assert.ok(raw.memory.buffer.byteLength < 96 << 20, `${raw.memory.buffer.byteLength} bytes`);
// At most 65536 fields in one call: 2 MiB of fields that read or write no byte would
// grow the memory above 96 MiB.
for (const [op, field, bytes] of [[1, ["skip", 0], ""], [1, ["align", 1], ""], [0, ["align", 1], undefined], [0, ["u8", 0], undefined]]) {
    const r = (await WebAssembly.instantiate(wasm, {})).exports;
    const run = n => {
        const text = new TextEncoder().encode(JSON.stringify({ encapsulation: false, bytes, fields: Array(n).fill(field) }));
        const at = r.input_buffer(text.length) >>> 0;
        new Uint8Array(r.memory.buffer, at, text.length).set(text);
        return r.ros_cdr_run(op);
    };
    assert.ok(run(65536) > 0, `${field} 65536`);
    assert.ok(run(65537) < 0, `${field} 65537`);
    assert.ok(r.memory.buffer.byteLength < 96 << 20, `${field}: ${r.memory.buffer.byteLength} bytes`);
}
await assert.rejects(rosCdrRead(wasm, "", Array(65537).fill(["skip", 0]), { encapsulation: false }), /65536 fields/);
console.log(`ros-cdr: ${checked} values`);
