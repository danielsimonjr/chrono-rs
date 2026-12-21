import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMotionProfiles } from "../web/chrono.mjs";

const profiles = await createMotionProfiles(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-profile.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n");
assert.equal(lines.length, 60);
for (const line of lines) {
    const [kind, a, b, c, d, e, x, ...expected] = line.split(",").map(Number);
    const actual = kind === 0 ? profiles.constAcc(x, a, b, c, d) : profiles.fillet3(x, a, b, c, d, e);
    assert.equal(actual.length, 4);
    assert.ok(actual.every((v, i) => Math.abs(v - expected[i]) < 5e-13), line);
}
assert.throws(() => profiles.constAcc(1, 1, 0.75, 0.25, 2), RangeError);
assert.throws(() => profiles.constAcc(0, 1, 0, 0.5, 1), RangeError);
assert.throws(() => profiles.fillet3(1, 0, 0, 1, 0, 0), RangeError);
assert.throws(() => profiles.fillet3(NaN, 1, 0, 1, 0, 0), RangeError);
