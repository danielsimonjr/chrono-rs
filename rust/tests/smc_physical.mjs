// Replay ChContactForcePhysicalSMC from smc-physical.csv through Wasm; see smc_physical.rs for the columns.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPhysicalSmcForce } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const parse = x => x.endsWith("nan") ? NaN : x.endsWith("inf") ? (x[0] === "-" ? -Infinity : Infinity) : Number(x);
const rows = (await readFile(new URL("smc-physical.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(parse));
// Closed form in the C++ operation order: 1e-11 relative to max(1 N, |force|), as in smc_physical.rs.
const TOLERANCE = 1e-11;
const reasons = [null, "mu_eff", "kn", "gn", "kt", "gt", "unsupported", "invalid"];
const law = await createPhysicalSmcForce(module);
assert.equal(rows.length, 322);
let worst = 0;
for (const r of rows) {
    const status = r[24], expected = r.slice(25, 28);
    const input = {
        law: ["hooke", "hertz", "other"][r[0]], tangential: ["none", "oneStep", "multiStep"][r[1]],
        slipThreshold: r[2], step: r[3], kn: r[4], gn: r[5], kt: r[6], gt: r[7], mu: r[8], adhesion: r[9],
        adhesionDmt: r[10], adhesionPerko: r[11], rolling: r[12], spinning: r[13], delta: r[14],
        normal: r.slice(15, 18), vel1: r.slice(18, 21), vel2: r.slice(21, 24),
    };
    if (r[0] === 2) {
        assert.equal(status, 7);
        assert.throws(() => law.evaluate(input));
        continue;
    }
    if (Number.isNaN(r[14])) {
        assert.equal(status, 0); // C++ returns 0 (Hooke) or NaN (Hertz); the port rejects the NaN overlap.
        assert.throws(() => law.evaluate(input), /not finite/);
        continue;
    }
    if (status) {
        assert.throws(() => law.evaluate(input), new RegExp(`: ${reasons[status]}$`));
        continue;
    }
    const force = law.evaluate(input);
    const scale = Math.max(1, Math.sqrt(expected.reduce((s, x) => s + x * x, 0)));
    const error = Math.sqrt(force.reduce((s, x, i) => s + (x - expected[i]) ** 2, 0)) / scale;
    assert.ok(error <= TOLERANCE, `${r}: ${force}`);
    worst = Math.max(worst, error);
}
// A wrong input length is rejected without touching the output.
assert.throws(() => law.evaluate({ kn: 1, gn: 0, kt: 0, gt: 0, mu: 0, delta: 1, normal: [0, 0], vel1: [0, 0, 0], vel2: [0, 0, 0] }));
const wasm = (await WebAssembly.instantiate(module)).exports;
wasm.input_buffer(8);
assert.equal(wasm.physical_smc_force_evaluate(0, 1), -7);
assert.equal(wasm.physical_smc_force_evaluate(0, 3), -7);
assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`smc-physical: ${rows.length} rows, largest relative error ${worst}`);
