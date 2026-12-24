// ChStaticNonLinearRheonomicAnalysis callback and end states.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { setup } from "./common/static_mesh.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("rheonomic-static.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const settings = [{}, {}, { maxIterations: 35, test: "residual", absoluteTolerance: 1e-9 },
    { maxIterations: 2 }, { relativeTolerance: 1e-7, absoluteTolerance: 1e-10 }, {}, {}];
const totals = [0, 0, 0];
const zero = [0, 0, 0];
const fields = ({ positions, reactions, motion }) => [positions[0], positions[1] ?? zero, motion[0].velocity,
    motion[1]?.velocity ?? zero, motion[0].acceleration, motion[1]?.acceleration ?? zero, reactions[0] ?? zero].flat();
for (const tied of [false, true]) {
    const links = tied ? [[3, 4]] : [];
    for (const [id, options] of settings.entries()) {
        const mesh = await setup(source, tied);
        const omega = id === 6 ? 0 : id < 2 ? 0.5 : 1.2;
        if (id === 6) {
            mesh.setPosition(3, [0, 0, 1]);
            if (tied) mesh.setPosition(4, [0, 0, 1]);
        } else {
            mesh.setLoad(3, [1, -1, 0.25]);
            if (tied) mesh.setLoad(4, [0.5, 1, -0.25]);
        }
        if (id === 5) mesh.setTetraDamping(0, { alpha: 0.3, beta: 0.015 });
        mesh.setVelocity(3, [1, 0, 0]);
        const history = [];
        function onIterationBegin(i, { positions, reactions }) {
            assert.equal(i, history.length);
            const motion = positions.map(([x, , z]) => ({
                velocity: [omega * z, 0, -omega * x],
                acceleration: [-omega * omega * x, 0, -omega * omega * z],
            }));
            history.push(fields({ positions, reactions, motion }));
            return motion;
        }
        const report = id === 0 ? mesh.doStaticNonlinearRheonomic({ links, onIterationBegin }) :
            mesh.doRheonomicStatic({ ...options, links, onIterationBegin });
        assert.equal(history.length, report.calls);
        history.push(fields(report));
        for (const [i, actual] of history.entries()) {
            const row = rows.shift();
            assert.equal(row.length, 30);
            const end = i === report.calls;
            const solves = end ? report.iterations : i;
            assert.deepEqual(row.slice(0, 9), [+tied, id, i, +end, report.maxIterations, solves, solves,
                +(end && report.converged), omega]);
            actual.forEach((v, j) => assert.ok(Math.abs(v - row[9 + j]) < 1e-10));
        }
        report.motion.forEach(({ velocity }, i) => {
            assert.deepEqual(mesh.node(i + 3).position, report.positions[i]);
            assert.deepEqual(mesh.node(i + 3).velocity, velocity);
        });
        totals[0] += report.calls;
        totals[1] += report.iterations;
        totals[2] += +report.converged;
    }
}
assert.equal(rows.length, 0);
assert.deepEqual(totals, [76, 74, 12]);
const mesh = await setup(source, true);
const links = [[3, 4]];
mesh.setVelocity(3, [1, 0, 0]);
const snapshot = () => [mesh.node(3), mesh.node(4), mesh.time];
const before = snapshot();
const failure = new Error("motion callback failed");
assert.throws(() => mesh.doRheonomicStatic({ links, onIterationBegin(i, { motion }) {
    if (i === 3) throw failure;
    return motion;
} }), error => error === failure);
for (const bad of [{ maxIterations: -1 }, { maxIterations: 10001 }, { maxIterations: 1.5 }, { test: "bad" },
    { absoluteTolerance: 0 }, { relativeTolerance: -1 }, { links: [[3, 4], [4, 3]] }])
    assert.throws(() => mesh.doRheonomicStatic({ links, onIterationBegin: () => assert.fail(), ...bad }), RangeError);
for (const values of [[], null, [1, 2], [{ velocity: zero, acceleration: [0, 0, Infinity] }, {}]])
    assert.throws(() => mesh.doRheonomicStatic({ links, onIterationBegin: () => values }), RangeError);
assert.throws(() => mesh.doRheonomicStatic({ onIterationBegin: (_, state) => state.motion }), RangeError);
assert.deepEqual(snapshot(), before);
const stopped = mesh.doRheonomicStatic({ links, maxIterations: 0, onIterationBegin: () => assert.fail() });
assert.equal(stopped.calls, 0);
assert.equal(stopped.converged, false);
assert.deepEqual(mesh.node(3).velocity, zero);
console.log("Rheonomic analysis matched 76 C++ callbacks, 74 solves and 14 endpoints");
