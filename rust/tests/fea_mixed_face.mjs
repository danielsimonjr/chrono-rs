// ChLoaderPressure on tetrahedron faces of the mixed mesh through WebAssembly: the fixture of fea_mixed_face.rs (two
// ChElementTetraCorot_4, a stiff and a plain face pressure, src/tests/rust/fea-mixed-face.sh) with the compiled normal
// and Jacobian, the documented normal, and the state after rejected calls.
// Tolerance as in fea_mixed_face.rs: 1e-12 on positions and velocities (largest native error 1.7e-15).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const STATE_TOL = 1e-12;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-mixed-face.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

async function build(compiledQuirks = true, loads = true) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    for (const r of rows.filter(r => r[0] === 1)) {
        assert.equal(mesh.addNode("xyz", { x: r.slice(2, 5), v: r.slice(5, 8) }, r[1] < 3), r[1]);
    }
    for (const ids of [[0, 1, 2, 3], [1, 2, 3, 4]]) {
        mesh.addTetra(ids, { density: 1000, young: 1e5, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    }
    if (loads) {
        assert.equal(mesh.addFacePressure(1, 1, 2000, 3, { stiff: true, compiledQuirks }), 0);
        assert.equal(mesh.addFacePressure(0, 0, -1000, 1, { compiledQuirks }), 1);
    }
    return mesh;
}

function replay(mesh) {
    let error = 0;
    for (let step = 1; step <= 50; step++) {
        mesh.step(1e-3);
        const r = rows.find(r => r[0] === 2 && r[1] === step);
        for (let n = 0; n < 5; n++) {
            const { x, v } = mesh.node(n, "xyz");
            [...x, ...v].forEach((a, i) => { error = Math.max(error, Math.abs(a - r[3 + 6 * n + i])); });
        }
    }
    return error;
}

{
    const error = replay(await build());
    console.log("largest error", error.toExponential(2));
    assert.ok(error <= STATE_TOL);
}

// The documented normal reverses the compiled load on these right-handed elements.
{
    const none = Array.from((await build(true, false)).residual());
    const compiled = Array.from((await build(true)).residual());
    const documented = Array.from((await build(false)).residual());
    none.forEach((n, i) => assert.ok(Math.abs(compiled[i] + documented[i] - 2 * n) < 1e-12));
}

// Rejections leave the mesh unchanged.
{
    const mesh = await build();
    const before = Array.from(mesh.residual());
    assert.throws(() => mesh.addFacePressure(2, 0, 1, 1));
    assert.throws(() => mesh.addFacePressure(0, 4, 1, 1));
    assert.throws(() => mesh.addFacePressure(0, 0, NaN, 1));
    assert.throws(() => mesh.addFacePressure(0, 0, 1, 0));
    assert.throws(() => mesh.addFacePressure(0, 0, 1, 6));
    assert.throws(() => mesh.addFacePressure(0, 0.5, 1, 1));
    assert.deepEqual(Array.from(mesh.residual()), before);
    assert.ok(replay(mesh) <= STATE_TOL);
}
console.log("fea_mixed_face.mjs: ok");
