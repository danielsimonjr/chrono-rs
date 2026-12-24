// Original ChStaticNonLinearRheonomicAnalysis. The C++ subclass imposes
// only Ct on the existing link. Chrono solves the derivatives and reactions.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { setup } from "./common/static_mesh.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("automatic-static.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const links = [[3, 4]];
let solves = 0, convergedCount = 0;
for (let model = 0; model < 4; model++) {
    for (const maxIterations of [1, 2, 5, 9, 20]) {
        const mesh = await setup(source, true);
        if (model !== 0) mesh.addTetra([0, 1, 2, 4], { density: 8, young: 240, poisson: 0.25 });
        if (model === 2)
            for (const i of [0, 1]) mesh.setTetraDamping(i, { alpha: 0.3, beta: 0.015 });
        mesh.setVelocity(3, [1, 0, 0]);
        mesh.setVelocity(4, [0, 1, 0]);
        mesh.setLoad(3, [1, -1, 0.25]);
        mesh.setLoad(4, [0.5, 1, -0.25]);
        const ct = model === 3 ? [0, 0, 0] : [0.4, -0.15, 0.2];
        const options = { links, maxIterations };
        if (model !== 3) options.constraintTimeDerivatives = [ct];
        if (maxIterations === 20) Object.assign(options, { test: "residual", absoluteTolerance: 1e-9 });
        const result = mesh.doAutomaticRheonomic(options);
        const { motion, positions, reactions, converged, positionSolves, velocitySolves } = result;
        const total = positionSolves + velocitySolves;
        solves += total;
        convergedCount += +converged;
        const row = rows.shift();
        assert.equal(row.length, 29);
        assert.equal(velocitySolves, maxIterations + 4);
        assert.deepEqual(row.slice(0, 8), [model, maxIterations, total, total, +converged, ...ct]);
        assert.deepEqual([positions.length, motion.length, reactions.length], [2, 2, 1]);
        for (let i = 0; i < 3; i++)
            assert.ok(Math.abs(motion[0].velocity[i] - motion[1].velocity[i] + ct[i]) < 1e-12);
        for (let i = 0; i < 2; i++) {
            const node = mesh.node(i + 3);
            assert.deepEqual(node.position, positions[i]);
            assert.deepEqual(node.velocity, motion[i].velocity);
        }
        assert.equal(Math.hypot(...motion[0].acceleration) > 1e-3, model === 1 || model === 2);
        const fields = [...positions, ...motion.map(m => m.velocity), ...motion.map(m => m.acceleration), ...reactions];
        fields.flat().forEach((v, i) => assert.ok(Math.abs(v - row[8 + i]) < (i < 12 ? 1e-11 : 1e-10)));
    }
}
assert.equal(rows.length, 0);
assert.deepEqual([solves, convergedCount], [293, 12]);
const mesh = await setup(source, true);
mesh.setVelocity(3, [1, 0, 0]);
const snapshot = () => [mesh.node(3), mesh.node(4), mesh.time];
const before = snapshot();
for (const bad of [{ maxIterations: 0 }, { maxIterations: 10001 }, { maxIterations: 1.5 },
    { constraintTimeDerivatives: [] }, { constraintTimeDerivatives: [[0, NaN, 1]] },
    { onIterationBegin: () => [] }, { links: [[3, 4], [4, 3]] }, { links: [] }])
    assert.throws(() => mesh.doAutomaticRheonomic({ links, ...bad }), RangeError);
assert.deepEqual(snapshot(), before);
console.log("Automatic motion matched 20 C++ states spanning 293 solves");
