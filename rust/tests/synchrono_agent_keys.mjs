// The key of SynEnvironmentAgent through Wasm against the C++ class
// (synchrono-agent-keys.csv, src/tests/rust/synchrono-agent-keys.sh, case 1):
// GetKey starts at (0, 0) as SynAgent.h:45 and the message source at (-1, -1)
// until SetKey. Usage: node rust/tests/synchrono_agent_keys.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynEnvironment } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const rows = readFileSync(new URL("synchrono-agent-keys.csv", import.meta.url), "utf8")
    .trim().split("\n").map(r => r.split(",").map(Number));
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
console.log("synchrono agent keys: 2 rows match");
