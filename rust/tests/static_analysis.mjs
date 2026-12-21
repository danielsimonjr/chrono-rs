// ChSystem::DoStaticAnalysis, DoStaticLinear and DoStaticNonlinear.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { setup } from "./common/static_mesh.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("static-analysis.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

let total = 0, exhausted = 0;
for (const tied of [false, true]) {
    const links = tied ? [[3, 4]] : [];
    for (const [id, maxIterations] of [1, 1, 1, 10, 0, 20, 4, 2, 60].entries()) {
        const mesh = await setup(source, tied);
        for (let sample = 0; sample < 5; sample++) {
            const row = rows.shift();
            assert.equal(row.length, 28);
            mesh.setLoad(3, row.slice(7, 10));
            mesh.setVelocity(3, [0.5, -1, 0.25]);
            if (tied) {
                mesh.setLoad(4, row.slice(10, 13));
                mesh.setVelocity(4, [-0.5, 0.2, 1]);
            }
            let report;
            switch (id) {
                case 0: report = mesh.doStaticLinear(links); break;
                case 1: report = mesh.doStaticAnalysis({ type: "linear", links }); break;
                case 2: report = mesh.doStaticNonlinear(1, links); break;
                case 3: report = mesh.doStaticNonlinear(undefined, links); break;
                case 4: report = mesh.doStaticAnalysis({ maxIterations: 0, links }); break;
                case 5: report = mesh.doStaticAnalysis({ links }); break;
                case 6:
                    report = mesh.doStaticAnalysis({ maxIterations, links,
                        relativeTolerance: 1e-6, absoluteTolerance: 1e-10 });
                    break;
                default:
                    report = mesh.doStaticAnalysis({ maxIterations, links, test: "residual", absoluteTolerance: 1e-10 });
            }
            const { iterations, converged, positions, reactions } = report;
            assert.deepEqual(row.slice(0, 7), [+tied, id, sample, maxIterations, iterations, iterations, mesh.time]);
            assert.equal(report.maxIterations, maxIterations);
            assert.equal(positions.length, tied ? 2 : 1);
            assert.equal(reactions.length, +tied);
            if (id < 2 || iterations < maxIterations) assert.equal(converged, true);
            if (id === 4 || (id >= 7 && iterations === maxIterations)) assert.equal(converged, false);
            total += iterations;
            exhausted += +!converged;
            for (const [i, p] of positions.entries()) {
                const node = mesh.node(i + 3);
                assert.deepEqual(p, node.position);
                assert.deepEqual(node.velocity, row.slice(22 + 3 * i, 25 + 3 * i));
                p.forEach((v, j) => assert.ok(Math.abs(v - row[13 + i * 3 + j]) < 1e-11));
            }
            if (tied) reactions[0].forEach((v, j) => assert.ok(Math.abs(v - row[19 + j]) < 1e-10));
        }
    }
}
assert.equal(rows.length, 0);
assert.equal(total, 180);
assert.equal(exhausted, 32);
const mesh = await setup(source, true);
mesh.setVelocity(3, [1, 2, 3]);
const snapshot = () => [mesh.node(3), mesh.node(4), mesh.time];
const before = snapshot();
for (const options of [{ maxIterations: -1 }, { maxIterations: 10001 }, { maxIterations: 2.5 },
    { type: "invalid" }, { test: "invalid" }, { test: "residual", relativeTolerance: 1e-5 },
    { absoluteTolerance: 0 }, { relativeTolerance: NaN }, { type: "linear", maxIterations: 1 },
    { links: [[2, 1]] }, { links: [[3, 4], [4, 3]] }, { unknown: 1 }])
    assert.throws(() => mesh.doStaticAnalysis(options), RangeError);
assert.throws(() => mesh.doStaticLinear(), RangeError); // Free mass without its tie has zero stiffness.
assert.throws(() => mesh.solveStaticLinks([[3, 4]], 1, 1e-13), RangeError);
assert.deepEqual(snapshot(), before);
const partial = mesh.doStaticNonlinear(1, [[3, 4]]);
assert.equal(partial.converged, false);
assert.equal(partial.iterations, 1);
assert.notDeepEqual(snapshot(), before);
console.log(`Static analysis matched 90 C++ states and 180 solves, ${exhausted} iteration limits`);
