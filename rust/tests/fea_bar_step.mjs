// ChElementBar in the linearized implicit Euler step of the mixed mesh through WebAssembly: runs 0 and 1 of the
// fixture of fea_bar_step.rs (src/tests/rust/fea-bar-step.sh) and the refusals of addBar.
// Tolerances as in fea_bar_step.rs: 1e-10 on the states.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const STATE_TOL = 1e-10;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-bar-step.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const points = [[-0.1, -0.1, 0], [0.1, -0.1, 0], [-0.1, 0.1, 0], [0, 0, 0.1], [0.4, 0, -0.1], [0.1, 0.2, 0.6], [0.8, -0.1, 0.5]];

async function build(held) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    points.forEach((x, i) => mesh.addNode("xyz", { x, v: i === 4 ? [0.1, 0.05, 0] : i === 5 ? held : [0, 0, 0] }, i >= 5));
    mesh.setMass(4, 0.2);
    mesh.setLoad(4, [3, -2, 5]);
    const e = Math.sin(0.1) / Math.sqrt(3);
    const body = mesh.addNode("xyzrot", { x: [0.4, 0, -0.2, Math.cos(0.1), e, e, e], v: [0.1, 0, 0, 0, 0.5, 0] });
    mesh.setMass(body, 2, [[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04]]);
    mesh.addTetra([0, 1, 2, 3], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    assert.equal(mesh.addBar([4, 5], { area: 1e-4, density: 2000, young: 2e7, damping: 0.002 }), 1);
    mesh.addBar([6, 4], { area: 2e-4, density: 1500, young: 1e7 });
    mesh.addBar([3, 4], { area: 1e-4, density: 3000, young: 3e6, damping: 0.002 });
    mesh.addBar([0, 5], { area: 1e-4, density: 2000, young: 1e6, damping: 0.01 });
    mesh.addFrameLink(4, body);
    return mesh;
}

for (const [run, held] of [[0, 0, 0], [0.3, -0.2, 0.1]].entries()) {
    const mesh = await build(held);
    const expected = rows.filter(r => r[0] === run);
    assert.equal(expected.length, 60);
    let worst = 0;
    for (const r of expected) {
        mesh.step(1e-3);
        const state = [7, 0, 1, 2, 3, 4].flatMap(n => {
            const { x, v } = mesh.node(n, n === 7 ? "xyzrot" : "xyz");
            return [...x, ...v];
        });
        assert.equal(state.length, 43);
        state.forEach((a, i) => { worst = Math.max(worst, Math.abs(a - r[3 + i])); });
    }
    console.log(`run ${run}: largest error ${worst.toExponential(2)}`);
    assert.ok(worst <= STATE_TOL, `${run} ${worst}`);
}

{
    const mesh = await build([0, 0, 0]);
    const good = { area: 1e-4, density: 2000, young: 1e7 };
    for (const [ids, change] of [[[0, 99], {}], [[0, 0], {}], [[0, 7], {}], [[0], {}], [[0, 1], { area: 0 }],
        [[0, 1], { density: -1 }], [[0, 1], { young: NaN }], [[0, 1], { damping: -1 }]]) {
        assert.throws(() => mesh.addBar(ids, { ...good, ...change }), undefined, JSON.stringify([ids, change]));
    }
    assert.equal(mesh.addBar([0, 1], good), 5);
}
console.log("fea_bar_step.mjs: ok");
