// ChBuilderBeamANCF_3243::BuildBeam through WebAssembly: the fixture of fea_builder_ancf.rs (four ANCF 3243 beams
// built between two points, first node fixed, 30 steps under gravity; src/tests/rust/fea-builder-ancf.sh), and the
// state after rejected builds.
// Tolerances as in fea_builder_ancf.rs: built nodes 1e-15, states 1e-10 (largest native errors 0 and 4.3e-13).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const BUILD_TOL = 1e-15;
const STATE_TOL = 1e-10;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-builder-ancf.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const beam = {
    count: 4, a: [0, 0, 0], b: [1, 0.2, 0], height: 0.02, width: 0.03, u: [1, 0.2, 0], v: [-0.2, 1, 0], w: [0, 0, 1],
    density: 1000, young: 1e7, poisson: 0.3, k1: 0.83, k2: 0.83, alpha: 0.01, fixFirst: true,
};

{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    assert.deepEqual(mesh.buildAncfBeam(beam), { nodes: [0, 1, 2, 3, 4], elements: [0, 1, 2, 3] });
    let error = 0;
    for (const r of rows.filter(r => r[0] === 1)) {
        mesh.node(r[1], "xyzDDD").x.forEach((a, i) => { error = Math.max(error, Math.abs(a - r[3 + i])); });
    }
    console.log("largest build error", error.toExponential(2));
    assert.ok(error <= BUILD_TOL);
    error = 0;
    for (const r of rows.filter(r => r[0] === 2)) {
        mesh.step(1e-3);
        for (let n = 0; n < 5; n++) {
            const { x, v } = mesh.node(n, "xyzDDD");
            [...x, ...v].forEach((a, i) => { error = Math.max(error, Math.abs(a - r[3 + 24 * n + i])); });
        }
    }
    console.log("largest state error", error.toExponential(2));
    assert.ok(error <= STATE_TOL);
}

{
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    for (const bad of [{ count: 0 }, { count: 4097 }, { a: [NaN, 0, 0] }, { b: [0, 0, 0] }, { height: 0 },
        { width: NaN }, { u: [0, 0] }, { poisson: -1 }]) {
        assert.throws(() => mesh.buildAncfBeam({ ...beam, ...bad }));
    }
    assert.throws(() => mesh.node(0, "xyzDDD"));
    assert.deepEqual(mesh.buildAncfBeam(beam).nodes, [0, 1, 2, 3, 4]);
    assert.deepEqual(mesh.buildAncfBeam({ ...beam, preInt: true }).elements, [4, 5, 6, 7]);
}
console.log("fea_builder_ancf.mjs: ok");
