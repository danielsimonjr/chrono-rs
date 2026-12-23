// SynApproachMessage sent alone through Wasm against synchrono-approach.sh:
// the C++ buffers decode to the C++ fields, encode again to the same bytes, and
// the compiled SynMessageFactory refusal comes back with compiledQuirks.
// Usage: node rust/tests/synchrono_approach.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynMessages } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const read = name => readFileSync(new URL(name, import.meta.url), "utf8").trim().split("\n");
const rows = read("synchrono-approach.csv").map(line => line.split(","));
const cases = read("synchrono-approach.hex").map(line => line.split(" "));
const codec = await createSynMessages(wasm);

// The token list of dump() in synchrono-approach.sh.
function tokens(e) {
    const head = [...e.source, ...e.destination];
    if (e.type !== "approach") return [...head, -1, -1];
    return [...head, e.time, e.lanes.length,
        ...e.lanes.flatMap(l => [l.width, l.control_points.length, ...l.control_points.flat()])];
}

let count = 0;
for (const [name, hex] of cases) {
    const bytes = Uint8Array.from(Buffer.from(hex, "hex"));
    const decoded = codec.decode(bytes);
    const expected = rows.filter(r => r[0] === name);
    assert.equal(decoded.length, expected.length, name);
    decoded.forEach((e, i) => {
        assert.equal(expected[i][1], String(i));
        assert.deepEqual(tokens(e), expected[i].slice(3).map(Number), `${name}[${i}]`);
        count++;
    });
    // The bytes of SynFlatBuffersManager again.
    assert.equal(Buffer.from(codec.encode(decoded)).toString("hex"), hex, name);
    // The factory of the compiled library has no branch for the message.
    assert.throws(() => codec.decode(bytes, { compiledQuirks: true }), name);
    assert.throws(() => codec.decode(bytes, { compiledQuirks: 1 }));
    // A damaged buffer is refused.
    assert.throws(() => codec.decode(bytes.subarray(0, bytes.length - 1)));
}
assert.equal(count, 5);
console.log(`synchrono approach: ${count} messages match`);
