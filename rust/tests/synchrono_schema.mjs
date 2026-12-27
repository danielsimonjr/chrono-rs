// The checks and enumerations of SynFlatBuffers_generated.h through createSynMessages (synchrono-schema.txt and the
// "enum" and "trait" rows of synchrono-exchange.txt, see rust/tests/synchrono_schema.rs). Exact.
// Usage: node rust/tests/synchrono_schema.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynMessages, synAgentKeys } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const messages = await createSynMessages(wasm);
const read = (name, kind) => readFileSync(new URL(name, import.meta.url), "utf8").trimEnd().split("\n")
    .map(line => line.split("\t")).filter(v => v[0] === kind).map(v => v.slice(1));
const bytes = (hex) => Uint8Array.from(hex.match(/../g) ?? [], b => parseInt(b, 16));

let checked = 0;
let own;
const buffers = read("synchrono-schema.txt", "buffer");
assert.equal(buffers.length, 28);
for (const [prefix, name, hex, cut, flip, bump] of buffers) {
    const sizePrefixed = prefix === "1", data = bytes(hex);
    const verdict = (b, want, what) => {
        assert.equal(messages.verify(b, { sizePrefixed }), want === "1", `${name} ${sizePrefixed} ${what}`);
        checked++;
    };
    verdict(data, "1", "whole");
    for (let n = 0; n < data.length; n++) {
        const b = data.slice(0, n);
        if (sizePrefixed && n >= 4) new DataView(b.buffer).setUint32(0, n - 4, true);
        verdict(b, cut[n], `cut ${n}`);
        const c = data.slice();
        c[n] ^= 255;
        verdict(c, flip[n], `flip ${n}`);
        c[n] = data[n] + 1;
        verdict(c, bump[n], `bump ${n}`);
    }
    // GetSizePrefixedBuffer and GetBuffer read the same messages from their two buffers.
    if (sizePrefixed) own = messages.decode(data);
    else assert.deepEqual(messages.decodePlain(data), own);
}
assert.ok(checked > 20000);

const types = read("synchrono-schema.txt", "types");
assert.equal(types.length, 27);
for (const [union, hex, want] of types) assert.equal(messages.verifyTypes(bytes(hex), union), want === "1", `${union} ${hex}`);
assert.throws(() => messages.verifyTypes(new Uint8Array(4), "color"), RangeError);

const unions = read("synchrono-schema.txt", "union");
assert.equal(unions.length, 16);
for (const [described, type, hex, want] of unions) {
    const { type: got, message } = messages.agentTable(bytes(hex));
    const value = [message.map?.state.time, message.time, message.num_wheels, message.num_track_shoes, message.num_props, 0].find(v => v !== undefined);
    assert.deepEqual([got, value], [Number(type), Number(want)], `${described} ${type}`);
    assert.throws(() => messages.agentTable(bytes(hex), 1), RangeError);
    const fits = (Number(type) % 2 === 0 && type !== "0") === (described === "1") && !["7", "8"].includes(type)
        || type === "7" && described === "0" || type === "8" && described === "1";
    if (fits) {
        const own = messages.decode(bytes(hex));
        assert.deepEqual(own[0].type, message.type);
        assert.deepEqual(messages.decode(messages.encode(own)), own);
    }
    else assert.throws(() => messages.decode(bytes(hex)), RangeError);
}

// NONE passes the check of the library and the decoder refuses it: the types of the message and its agent state, and of an SCM terrain.
for (const [hex, types] of [[unions[0][2], 2], [buffers.find(b => b[0] === "1" && b[1] === "scm")[2], 1]]) {
    const data = bytes(hex);
    const refused = [...data.keys()].filter(k => {
        if (data[k] !== 1) return false;
        const b = data.slice();
        b[k] = 0;
        if (!messages.verify(b)) return false;
        try { messages.decode(b); } catch { return true; }
        return false;
    });
    assert.ok(refused.length >= types);
}

const { schema } = messages;
const enums = read("synchrono-exchange.txt", "enum");
assert.equal(enums.length, 4);
for (const [name, low, high, values, names] of enums) {
    assert.equal(schema[name].join(), names);
    assert.deepEqual([low, high, values], ["0", String(schema[name].length - 1), schema[name].map((_, k) => k).join()]);
}
// The TypeTraits: a class of the message union has its own type, the others travel in an Agent (1 state, 2 description)
// or Terrain message (5). The messages are those of the buffers above.
const traits = read("synchrono-exchange.txt", "trait");
assert.equal(traits.length, 13);
for (const [name, type, agent, terrain] of traits) {
    const data = name === "environment_description" ? unions.find(u => u[0] === "1" && u[1] === "6")[2]
        : buffers.find(b => b[0] === "1" && b[1] === name)[2];
    const [message] = messages.decode(bytes(data));
    const want = Number(type) || (Number(terrain) ? 5 : Number(agent) % 2 === 1 ? 1 : 2);
    assert.equal(messages.messageType(message), want, name);
    if (Number(agent)) assert.equal(messages.agentTable(bytes(data)).type, Number(agent), name);
    else assert.throws(() => messages.agentTable(bytes(data)), RangeError, name);
}
// The generated AgentKey() is zero, and the C++ AgentKey() is [-1, -1].
const [zeroKey] = read("synchrono-exchange.txt", "zero")[0];
assert.equal((await synAgentKeys(wasm, [0, 0])).flatbuffersKey, zeroKey);
assert.notEqual((await synAgentKeys(wasm)).flatbuffersKey, zeroKey);

// NodeLevel() is zero, and a description has no wheels before it says so.
assert.deepEqual([schema.nodeLevel, schema.wheels], [[0, 0, 0], 0]);
console.log(`synchrono schema ok, ${checked} verdicts`);
