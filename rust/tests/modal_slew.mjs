// Full FE branch from utest_MOD_slewing_beam, regenerated with modal-slew.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { simulateSlewingBeam } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("modal-slew.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 2501);
const samples = await simulateSlewingBeam(module);
assert.equal(samples.length, rows.length);
for (const start of [0, 1500]) {
    const peak = [0, 0, 0, 0], error = [0, 0, 0, 0];
    for (let i = start; i < rows.length; ++i) {
        const row = rows[i], s = samples[i];
        assert.equal(row.length, 6);
        assert.equal(s.time, row[0]);
        assert.ok(Math.abs(row[3]) < 1e-9);
        if (s.time >= 15) assert.ok(Math.abs(s.hubAngle - (s.time - 7.5)) < 1e-13);
        const values = [s.axial, s.transverse, s.rotation, s.torque];
        [row[1], row[2], row[4], row[5]].forEach((v, j) => {
            peak[j] = Math.max(peak[j], Math.abs(v));
            error[j] = Math.max(error[j], Math.abs(values[j] - v));
        });
    }
    const relative = error.map((x, i) => x / peak[i]);
    console.log({ start: rows[start][0], peak, error, relative });
    [1e-5, 1e-4, 1e-4, 0.01].forEach((tol, j) => assert.ok(relative[j] < tol));
}

const custom = { elements: 6, length: 6, spinup: 0.5, dt: 0.005, steps: 125 };
const forward = await simulateSlewingBeam(module, { ...custom, speed: 0.25 });
const reverse = await simulateSlewingBeam(module, { ...custom, speed: -0.25 });
assert.equal(forward.length, 126);
forward.forEach((s, i) => {
    assert.ok(Math.abs(s.axial - reverse[i].axial) < 1e-11);
    assert.ok(Math.abs(s.transverse + reverse[i].transverse) < 1e-11);
    assert.ok(Math.abs(s.torque + reverse[i].torque) < 1e-9);
});
for (const bad of [{ elements: 0 }, { steps: 3.5 }, { damping: -1 }, { speed: Infinity },
    { dt: 0 }, { bendingRigidity: NaN }, { massPerLength: -1 }, { steps: 65536 }]) {
    await assert.rejects(simulateSlewingBeam(module, bad), RangeError);
}
