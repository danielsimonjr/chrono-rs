// ChLoaderForceOnSurface on the shells of the mixed mesh through WebAssembly: the fixture of fea_mixed_surface.rs (an
// ANCF 3423 and a Reissner shell with three point forces, src/tests/rust/fea-mixed-surface.sh) with the compiled row
// shift behind fixed nodes, and the state after rejected calls.
// Tolerance as in fea_mixed_surface.rs: 1e-10 on the states (largest native error 2.5e-12).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const STATE_TOL = 1e-10;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-mixed-surface.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));

async function build(compiledQuirks = true) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, 0] });
    mesh.setCompiledQuirks(true);
    for (const r of rows.filter(r => r[0] === 1)) {
        const [kind, np, nv] = r[2] === 1 ? ["xyzD", 6, 6] : ["xyzrot", 7, 6];
        assert.equal(mesh.addNode(kind, { x: r.slice(3, 3 + np), v: r.slice(3 + np, 3 + np + nv) }, [0, 3, 4, 7].includes(r[1])), r[1]);
    }
    mesh.addShellAncf([0, 1, 2, 3], { lengthX: 0.3, lengthY: 0.3, alpha: 0.01, layers: [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3 }] });
    mesh.addReissner([4, 5, 6, 7], { layers: [{ thickness: 0.01, density: 500, young: 1e6, poisson: 0.3, shearFactor: 1, torqueFactor: 0.1, damping: 0.01 }] });
    assert.equal(mesh.addSurfaceForce(0, 0.5, -0.25, [0, 0, -3], compiledQuirks), 0);
    assert.equal(mesh.addSurfaceForce(0, 1, 1, [0.5, 0.2, 1], compiledQuirks), 1);
    assert.equal(mesh.addSurfaceForce(1, 0.2, 0.4, [0, 1, -2], compiledQuirks), 2);
    return mesh;
}

function replay(mesh) {
    let error = 0;
    for (let step = 1; step <= 40; step++) {
        mesh.step(1e-3);
        const r = rows.find(r => r[0] === 2 && r[1] === step);
        let k = 3;
        for (let n = 0; n < 8; n++) {
            const { x, v } = mesh.node(n, n < 4 ? "xyzD" : "xyzrot");
            [...x, ...v].forEach((a, i) => { error = Math.max(error, Math.abs(a - r[k + i])); });
            k += x.length + v.length;
        }
    }
    return error;
}

{
    const error = replay(await build());
    console.log("largest error", error.toExponential(2));
    assert.ok(error <= STATE_TOL);
    assert.ok(replay(await build(false)) > 1e-6);
}

{
    const mesh = await build();
    const before = Array.from(mesh.residual());
    assert.throws(() => mesh.addSurfaceForce(2, 0, 0, [0, 0, 0]));
    assert.throws(() => mesh.addSurfaceForce(0, 1.5, 0, [0, 0, 0]));
    assert.throws(() => mesh.addSurfaceForce(0, 0, NaN, [0, 0, 0]));
    assert.throws(() => mesh.addSurfaceForce(0, 0, 0, [Infinity, 0, 0]));
    assert.throws(() => mesh.addSurfaceForce(0, 0, 0, [0, 0]));
    assert.deepEqual(Array.from(mesh.residual()), before);
    assert.ok(replay(mesh) <= STATE_TOL);
}
console.log("fea_mixed_surface.mjs: ok");
