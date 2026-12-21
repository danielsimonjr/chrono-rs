// ChStaticNonLinearAnalysisIncremental from static-analysis.sh BUILD OUT --incremental.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { setup } from "./common/static_mesh.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("incremental-static.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const growth = { incrementalSteps: 4, initialDelay: 0, growthTolerance: 0.5, damping: 1.8 };
const cases = [
    {},
    { incrementalSteps: 4, maxIterations: 10, relativeTolerance: 1e-6, absoluteTolerance: 1e-9, damping: 0.7 },
    { incrementalSteps: 3, maxIterations: 30, test: "residual", absoluteTolerance: 1e-9 },
    growth, { ...growth, adaptiveNewton: false },
    { incrementalSteps: 2, maxIterations: 0 },
    { incrementalSteps: 3, maxIterations: 12 },
];
const totals = [0, 0, 0];
for (const tied of [false, true]) {
    const links = tied ? [[3, 4]] : [];
    for (const [id, settings] of cases.entries()) {
        const mesh = await setup(source, tied);
        mesh.setVelocity(3, [1, 0, 0]);
        if (tied) mesh.setVelocity(4, [0, 1, 0]);
        const states = [], loads = [];
        const report = mesh.doIncrementalStatic({ ...settings, links, onLoadScaling(scale, index, state) {
            assert.equal(index, states.length);
            assert.equal(scale, (index + 1) / (settings.incrementalSteps ?? 6));
            states.push(state);
            const offset = id === 6 ? state.positions[0][0] : 0;
            const point = tied ? [0.5 * scale, scale, 0.25 * scale] : [0, 0, 0];
            const tip = [3 + offset, -2, 1].map((v, i) => v * scale - point[i]);
            loads.push([tip, point]);
            return tied ? [[3, tip], [4, point]] : [[3, tip]];
        } });
        states.push(report);
        assert.equal(report.increments.length, settings.incrementalSteps ?? 6);
        for (const [i, step] of report.increments.entries()) {
            const row = rows.shift();
            assert.equal(row.length, 25);
            const { scale, iterations, reductions, converged } = step;
            assert.deepEqual(row.slice(0, 10), [+tied, id, i, scale, report.maxIterations,
                report.incrementalSteps, iterations, iterations, reductions, +converged]);
            totals[0] += iterations;
            totals[1] += reductions;
            totals[2] += +converged;
            const { positions, reactions } = states[i + 1];
            assert.equal(positions.length, tied ? 2 : 1);
            assert.equal(reactions.length, +tied);
            const values = [...loads[i], positions[0], positions[1] ?? [0, 0, 0], reactions[0] ?? [0, 0, 0]];
            values.flat().forEach((v, j) => assert.ok(Math.abs(v - row[10 + j]) < 1e-11));
        }
        report.positions.forEach((p, i) => {
            assert.deepEqual(mesh.node(i + 3).position, p);
            assert.deepEqual(mesh.node(i + 3).velocity, [0, 0, 0]);
        });
    }
}
assert.equal(rows.length, 0);
assert.deepEqual(totals, [210, 32, 24]);
const mesh = await setup(source, true);
const links = [[3, 4]];
const snapshot = () => [mesh.node(3), mesh.node(4), mesh.time];
const before = snapshot();
const failure = new Error("load callback failed");
assert.throws(() => mesh.doIncrementalStatic({ links, onLoadScaling(scale, i) {
    if (i === 3) throw failure;
    return [[3, [scale, 0, 0]]];
} }), error => error === failure);
for (const bad of [{ maxIterations: -1 }, { maxIterations: 10000 }, { incrementalSteps: 0 },
    { incrementalSteps: 2.5 }, { initialDelay: -1 }, { growthTolerance: 0 }, { adaptiveNewton: 1 },
    { damping: NaN }, { test: "bad" }, { absoluteTolerance: 0 }, { links: [[3, 4], [4, 3]] }])
    assert.throws(() => mesh.doIncrementalStatic({ links, onLoadScaling: () => assert.fail(), ...bad }), RangeError);
for (const edits of [null, [[10, [0, 0, 0]]], [[3, [NaN, 0, 0]]], [[3, [0, 0, 0]], [3, [1, 0, 0]]]])
    assert.throws(() => mesh.doIncrementalStatic({ links, onLoadScaling: () => edits }), RangeError);
assert.throws(() => mesh.doIncrementalStatic({ onLoadScaling: () => [] }), RangeError);
assert.deepEqual(snapshot(), before);
assert.equal(mesh.doIncrementalStatic({ links, onLoadScaling: () => [] }).increments.length, 6);
console.log("Incremental statics matched 52 C++ loads, 210 solves, 32 halvings and all convergence results");
