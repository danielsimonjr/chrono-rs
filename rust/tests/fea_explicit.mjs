// ChSolverLumped on two damped ChElementBar elements under a persistent tip load.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-explicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const methods = [undefined, "euler", "heun", "rk4"];
const dt = 1 / 128;
const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
assert.equal(rows.length, 128 * methods.length);

for (const [id, method] of methods.entries()) {
    const mesh = await createMesh(module);
    for (const x of [0, 1, 2]) mesh.addNode([x, 0, 0], x === 0);
    mesh.addBar(0, 1, material);
    mesh.addBar(1, 2, material);
    mesh.setLoad(2, [1, 2, -0.5]);
    assert.deepEqual([0, 1, 2].map(i => mesh.node(i).mass), [2, 4, 2]);
    const anchor = mesh.node(0);
    const snapshot = () => [mesh.time, mesh.node(0), mesh.node(1), mesh.node(2), mesh.bar(0), mesh.bar(1)];
    for (let step = 1; step <= 128; step++) {
        const [kind, index, time, ...expected] = rows[128 * id + step - 1];
        assert.deepEqual([kind, index, time, expected.length], [id, step, dt * step, 12]);
        if (step === 65) {
            // Retry from a moving, stressed configuration after rejected steps.
            const before = snapshot();
            for (const args of [[dt, "unknown"], [dt, null], [0, method], [NaN, method], [Number.MAX_VALUE, method]]) {
                assert.throws(() => mesh.step(...args), RangeError);
                assert.deepEqual(snapshot(), before);
            }
        }
        if (method === undefined) mesh.step(dt);
        else mesh.step(dt, method);
        assert.equal(mesh.time, time);
        assert.deepEqual(mesh.node(0), anchor);
        const actual = [mesh.node(1), mesh.node(2)].flatMap(node => [...node.position, ...node.velocity]);
        actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-12,
            `method ${id}, step ${step}, component ${i}: ${x} vs ${expected[i]}`));
    }
}
