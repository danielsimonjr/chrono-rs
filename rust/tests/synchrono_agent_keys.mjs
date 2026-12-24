// The key of SynEnvironmentAgent through Wasm against the C++ class
// (synchrono-agent-keys.csv, src/tests/rust/synchrono-agent-keys.sh, case 1):
// GetKey starts at (0, 0) as SynAgent.h:45 and the message source at (-1, -1)
// until SetKey. Usage: node rust/tests/synchrono_agent_keys.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynEnvironment, createSynMessages, synAgentKeys } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const rows = readFileSync(new URL("synchrono-agent-keys.csv", import.meta.url), "utf8")
    .trim().split("\n").map(r => r.split(",").map(Number));
// Cases 2 to 4: the AgentKey operators (unique ids), GetFlatbuffersKey and SynPose(position, quaternion).
const operators = rows.filter(r => r[0] === 2);
assert.equal(operators.length, 10);
for (const [, an, aa, bn, ba, eq, lt, id, hash] of operators) {
    const k = await synAgentKeys(wasm, [an, aa], [bn, ba]);
    assert.deepEqual([k.equal, k.less, k.uniqueId, k.keyString], [eq === 1, lt === 1, id, `${an}.${aa}`], `${an}.${aa} ${bn}.${ba}`);
    assert.equal(BigInt.asIntN(64, BigInt(k.hash)), BigInt(hash));
}
const fallback = await synAgentKeys(wasm);
assert.deepEqual([fallback.keyString, fallback.equal, fallback.hash], ["-1.-1", true, "18446744073709551615"]);
assert.equal((await synAgentKeys(wasm, [46341, 0])).uniqueId, null);
await assert.rejects(synAgentKeys(wasm, [1.5, 0]));
for (const [, node, agent, , , size, w0, w1] of rows.filter(r => r[0] === 3)) {
    const bytes = Buffer.from((await synAgentKeys(wasm, [node, agent])).flatbuffersKey, "hex");
    assert.deepEqual([bytes.length, bytes.readUInt32LE(0), bytes.readUInt32LE(4)], [size, w0, w1]);
}
const syn = await createSynMessages(wasm);
const poses = rows.filter(r => r[0] === 4);
assert.equal(poses.length, 4);
for (const [, , px, py, pz, e0, e1, e2, e3] of poses) {
    // A pose without derivatives is SynPose(position, quaternion).
    const message = { source: [1, 1], destination: [-1, -1], type: "copter_state", time: 0, chassis: { pos: [px, py, pz], rot: [e0, e1, e2, e3] }, propellers: [] };
    const [back] = syn.decode(syn.encode([message]));
    assert.deepEqual(back.chassis, { pos: [px, py, pz], rot: [e0, e1, e2, e3], pos_dt: [0, 0, 0], rot_dt: [0, 0, 0, 0], pos_dt2: [0, 0, 0], rot_dt2: [0, 0, 0, 0] });
}
assert.throws(() => syn.encode([{ source: [1, 1], destination: [-1, -1], type: "copter_state", time: 0, chassis: { pos: [0, 0, 0], rot: [1, 0, 0, 0], pos_dt: [0, 0, 0] }, propellers: [] }]));
const env = await createSynEnvironment(wasm);
const cases = rows.filter(r => r[0] === 1);
assert.equal(cases.length, 2);
for (const [, phase, node, agent, id, sn, sa, dn, da] of cases) {
    if (phase === 1) env.setKey([2, 5]);
    assert.deepEqual(env.key(), { key: [node, agent], id }, `phase ${phase}`);
    // The state message; the C++ description message carries the same source.
    assert.deepEqual(env.message().source, [sn, sa], `phase ${phase}`);
    assert.deepEqual([dn, da], [sn, sa]);
}
// A rejected key leaves the key as it was.
assert.throws(() => env.setKey([2.5, 1]));
assert.deepEqual(env.key(), { key: [2, 5], id: 5 });
console.log("synchrono agent keys: 20 rows match");
