// Modal requests in Hz through Wasm against the compiled ChModalAnalysisUndamped of modal_analysis_hz.rs, at the same
// tolerances: the four elastic eigenvalues within 1e-12 relative, the three mechanism eigenvalues within 1e-5 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createModalEigen } from "../web/chrono.mjs";

const RELATIVE = 1e-12, ZERO = 1e-5;
const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const modal = await createModalEigen(source);
const rows = (await readFile(new URL("modal-analysis-hz.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
const entries = row => {
    const [, r, c, ...data] = row, out = [];
    for (let i = 0; i < r; i++) for (let j = 0; j < c; j++) if (data[i * c + j] !== 0) out.push([i, j, data[i * c + j]]);
    return out;
};
const system = { size: rows[0][1], constraints: rows[2][1], stiffness: entries(rows[0]), mass: entries(rows[1]),
    jacobian: entries(rows[2]) };
const expected = rows[3].slice(2).filter((_, i) => i % 2 === 0).sort((a, b) => b - a);
const result = modal.undampedModes(system, { requests: [[4, 0.5], [3, 9]], positionsOnly: true });
const actual = result.eigenvalues.map(z => z[0]).sort((a, b) => b - a);
assert.equal(actual.length, 7);
let worst = 0;
actual.forEach((a, i) => {
    const e = expected[i];
    if (Math.abs(e) < 1e-3) assert.ok(Math.abs(a - e) < ZERO, `${a} vs ${e}`);
    else {
        worst = Math.max(worst, Math.abs(a - e) / Math.abs(e));
        assert.ok(Math.abs(a - e) < RELATIVE * Math.abs(e), `${a} vs ${e}`);
    }
});
// As rad/s the requests select other modes: no eigenvalue below -500.
const other = modal.undampedModes(system, { requests: [[4, 0.5 / (2 * Math.PI)], [3, 9 / (2 * Math.PI)]] });
assert.ok(other.eigenvalues.every(z => z[0] > -500));
console.log(`modal-analysis-hz: 7 modes, elastic eigenvalues within ${worst}`);
