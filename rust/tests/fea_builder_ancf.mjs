// ChBuilderBeamANCF_3243 and ChBuilderBeamANCF_3333 through WebAssembly: the fixtures of fea_builder_ancf.rs (four
// ANCF 3243 and three ANCF 3333 beams built between two points, first node fixed, 30 steps under gravity;
// src/tests/rust/fea-builder-ancf.sh), and the state after rejected builds.
// Tolerances as in fea_builder_ancf.rs: built nodes 1e-15, states 1e-10 (largest native errors 0, 4.3e-13 and 1.0e-12).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const BUILD_TOL = 1e-15;
const STATE_TOL = 1e-10;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const beam = {
    count: 4, a: [0, 0, 0], b: [1, 0.2, 0], height: 0.02, width: 0.03, gradients: [[1, 0.2, 0], [-0.2, 1, 0], [0, 0, 1]],
    density: 1000, young: 1e7, poisson: 0.3, k1: 0.83, k2: 0.83, alpha: 0.01, fixFirst: true,
};

for (const [name, options, kind, width, nodes, elements] of [
    ["fea-builder-ancf.csv", beam, "xyzDDD", 12, [0, 1, 2, 3, 4], [0, 1, 2, 3]],
    ["fea-builder-ancf-3333.csv", { ...beam, type: 3333, count: 3, gradients: [[-0.2, 1, 0], [0, 0, 1]] }, "xyzDD", 9,
        [0, 1, 2, 3, 4, 5, 6], [0, 1, 2]],
]) {
    const rows = await table(name);
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    assert.deepEqual(mesh.buildAncfBeam(options), { nodes, elements });
    let error = 0;
    for (const r of rows.filter(r => r[0] === 1)) {
        mesh.node(r[1], kind).x.forEach((a, i) => { error = Math.max(error, Math.abs(a - r[3 + i])); });
    }
    console.log(name, "largest build error", error.toExponential(2));
    assert.ok(error <= BUILD_TOL);
    error = 0;
    for (const r of rows.filter(r => r[0] === 2)) {
        mesh.step(1e-3);
        for (const n of nodes) {
            const { x, v } = mesh.node(n, kind);
            [...x, ...v].forEach((a, i) => { error = Math.max(error, Math.abs(a - r[3 + 2 * width * n + i])); });
        }
    }
    console.log(name, "largest state error", error.toExponential(2));
    assert.ok(error <= STATE_TOL);
}

{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    for (const bad of [{ count: 0 }, { count: 4097 }, { a: [NaN, 0, 0] }, { b: [0, 0, 0] }, { height: 0 },
        { width: NaN }, { gradients: [[1, 0, 0], [0, 1, 0]] }, { gradients: [[0, 0], [0, 1, 0], [0, 0, 1]] },
        { poisson: -1 }, { type: 3333 }, { type: 3242 }]) {
        assert.throws(() => mesh.buildAncfBeam({ ...beam, ...bad }));
    }
    assert.throws(() => mesh.node(0, "xyzDDD"));
    assert.deepEqual(mesh.buildAncfBeam(beam).nodes, [0, 1, 2, 3, 4]);
    assert.deepEqual(mesh.buildAncfBeam({ ...beam, preInt: true }).elements, [4, 5, 6, 7]);
}
console.log("fea_builder_ancf.mjs: ok");
