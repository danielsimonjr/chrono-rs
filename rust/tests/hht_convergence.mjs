import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderAssembly, createSliderPendulum, createSpringNetwork } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
for (const [source, count] of [["step-control", 36], ["slider-control", 16], ["slider-assembly", 8]]) {
    const text = await readFile(new URL(source + "-convergence.txt", import.meta.url), "utf8");
    const rows = text.trim().split("\n");
    assert.equal(rows.length, count);
    for (const line of rows) {
        const fields = line.split("\t");
        assert.equal(fields.length, 13);
        const r = fields.slice(0, 11).map(Number);
        const [id, dt, maxIterations, enabled] = r;
        const network = source === "step-control";
        const full = source === "slider-assembly";
        const stateTolerance = network ? (enabled ? 1e-3 : 1e-10) : 1e-8;
        const options = { policy: { enabled: !!enabled }, maxIterations, stateTolerance,
            multiplierTolerance: full ? 1e-8 : 1e-6, relativeTolerance: maxIterations === 11 ? 0.1 : 1e-5 };
        let model;
        if (network) {
            model = await createSpringNetwork(module, {
                masses: [1], springs: [{ a: 0, stiffness: 30, cubic: 1e5, damping: 0.5 }],
                hhtAlpha: id, maxIterations, tolerance: stateTolerance,
            });
            model.initialize({ velocity: [2] });
        } else if (full) {
            model = await createSliderAssembly(module, { joint: id ? "mate" : "lock",
                amplitude: 0.025, angularFrequency: 6, redundantGuide: true });
        } else {
            model = await createSliderPendulum(module, { alpha: id });
        }
        assert.equal(model.convergence(), null);
        const run = t => network ? model.stepControlled(t, [0], options) : model.stepControlled(t, options);
        const work = run(dt);
        assert.deepEqual([work.iterations, work.terminated], r.slice(4, 6));
        if (maxIterations === 7 && dt === 0.25) assert.ok(work.rejected > 0 && work.accepted > 1);
        const check = model.convergence();
        assert.equal(check.absoluteTolerance, stateTolerance);
        assert.equal(check.converged, !work.terminated);
        assert.equal(check.residualPassed, r[6] < stateTolerance && r[7] < stateTolerance);
        assert.equal(check.updatePassed, r[8] < 1 && r[9] < 1);
        assert.ok(Number.isFinite(check.estimatedRate));
        const values = [check.dynamicsResidual, check.constraintViolation, check.stateWrms,
            check.multiplierWrms, check.estimatedRate];
        values.forEach((x, i) => {
            const y = r[i + 6];
            const tolerance = i === 1 ? 1e-14 : 2e-9 * Math.max(1, Math.abs(y));
            assert.ok(Math.abs(x - y) < tolerance, `${source} ${id} ${dt} ${maxIterations} field ${i}: ${x} vs ${y}`);
        });
        // At roundoff the two independent constraint solves can produce
        // zero vs ~1e-17. Test that magnitude above and all remaining text.
        const normalize = s => r[7] > 0 && r[7] < 1e-15 ? s.replace(/\|C\| = [^ ]+/, "|C| = ~0") : s;
        assert.equal(normalize(check.residualTestReport), normalize(fields[11]));
        assert.equal(normalize(check.convergenceReport), normalize(fields[12]));
        assert.throws(() => run(-1), RangeError);
        assert.deepEqual(model.convergence(), check);
        if (network) {
            model.initialize();
            assert.equal(model.convergence(), null);
        }
    }
}
