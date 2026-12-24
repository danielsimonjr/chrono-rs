// ChLoadNodeXYZBodyBushing in the mixed mesh through WebAssembly: the fixture of fea_xyz_body_bushing.rs
// (src/tests/rust/fea-xyz-body-bushing.sh), two bushings with ChFunctionInterp force tables, stiff and plain, and
// the refusals of addXyzBodyBushing.
// Tolerances as in fea_xyz_body_bushing.rs: 1e-11 on the plain run, 3e-7 on the stiff one, whose backward
// differences magnify the last bit of forces of tens of newtons by 1e8. GetForce after a compiled step is the force
// at its end, which bodyLoadOutput reports after the next step. The tables of one mesh hold at most 262,144
// points: 21 bushings with three tables of 4,096 points fit, the 22nd is refused, and a step stays below 96 MiB.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const PLAIN_TOL = 1e-11;
const STIFF_TOL = 3e-7;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-xyz-body-bushing.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 102);

async function build(initial, stiff) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    assert.equal(mesh.addNode("xyzrot", { x: initial.slice(3, 10), v: initial.slice(10, 16) }), 0);
    for (let n = 0; n < 4; n++) mesh.addNode("xyz", { x: initial.slice(16 + 6 * n, 19 + 6 * n), v: initial.slice(19 + 6 * n, 22 + 6 * n) });
    mesh.setMass(0, 2, [[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04]]);
    mesh.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    assert.equal(mesh.addXyzBodyBushing(1, 0, {
        forceX: { points: [[-0.005, 2], [0, 0], [0.005, -3]] },
        forceY: { points: [[-0.01, 2], [0.005, -1], [0.02, -5]], extrapolate: true },
        damping: [1, 2, 3], stiff,
    }), 0);
    const turn = 0.2;
    mesh.addXyzBodyBushing(2, 0, {
        frame: { position: [0.1, -0.1, -0.2], rotation: [Math.cos(turn), 0, 0, Math.sin(turn)] },
        forceX: { points: [[-1, 100], [1, -100]], extrapolate: true },
        forceY: { points: [[-0.02, 3], [0.02, -3]] },
        forceZ: { points: [[-0.5, 30], [-0.3, 10], [-0.2, 0]], extrapolate: true },
        damping: [0.5, 0.5, 0.5],
    });
    return mesh;
}
const state = mesh => [0, 1, 2, 3, 4].flatMap(n => {
    const { x, v } = mesh.node(n, n === 0 ? "xyzrot" : "xyz");
    return [...x, ...v];
});
const forces = mesh => [0, 1].flatMap(i => mesh.bodyLoadOutput(i).force);

for (const [run, tolerance] of [[0, STIFF_TOL], [1, PLAIN_TOL]]) {
    const expected = rows.filter(r => r[0] === run);
    const mesh = await build(expected[0], run === 0);
    let worst = 0;
    for (let step = 1; step <= 50; step++) {
        mesh.step(2e-3);
        state(mesh).forEach((x, i) => (worst = Math.max(worst, Math.abs(x - expected[step][3 + i]))));
        if (step > 1) forces(mesh).forEach((f, i) => (worst = Math.max(worst, Math.abs(f - expected[step - 1][40 + i]))));
    }
    console.log(`run ${run}: largest error ${worst.toExponential(2)}`);
    assert.ok(worst <= tolerance, `${run} ${worst}`);
}

// Refusals leave the mesh unchanged.
const mesh = await build(rows[0], false);
const reference = await build(rows[0], false);
for (const [node, body, options] of [[0, 0, {}], [1, 2, {}], [9, 0, {}], [1, 0, { stiff: 1 }],
    [1, 0, { frame: { position: [0, 0, 0], rotation: [2, 0, 0, 0] } }], [1, 0, { damping: [NaN, 0, 0] }],
    [1, 0, { forceX: { points: [] } }], [1, 0, { forceX: { points: [[0, 1], [0, 2]] } }],
    [1, 0, { forceX: { points: [[0, NaN]] } }], [1, 0, { forceY: { points: [[0, 1]], extrapolate: 1 } }]])
    assert.throws(() => mesh.addXyzBodyBushing(node, body, options), RangeError);
mesh.step(2e-3);
reference.step(2e-3);
assert.deepEqual(state(mesh), state(reference));
// The table limit of one mesh.
{
    const big = await build(rows[0], false);
    const table = { points: Array.from({ length: 4096 }, (_, i) => [i * 1e-4 - 0.2, 10 * Math.sin(i)]), extrapolate: true };
    for (let i = 0; i < 21; i++) big.addXyzBodyBushing(1 + (i % 4), 0, { forceX: table, forceY: table, forceZ: table, stiff: true });
    assert.throws(() => big.addXyzBodyBushing(1, 0, { forceX: table, forceY: table, forceZ: table }), RangeError);
    big.addXyzBodyBushing(1, 0, { forceX: { points: [[0, 1]] } });
    big.step(2e-3);
    assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
    const fresh = await build(rows[0], false);
    fresh.addXyzBodyBushing(1, 0, { forceX: table, forceY: table, forceZ: table });
}
// GetDamping, GetStiffness, GetRestLength and Clone: a copy of bushing 1 steps as bushing 1 added a second time.
{
    const m = await build(rows[0], true);
    assert.deepEqual(m.xyzBushingDamping(0), [1, 2, 3]);
    assert.deepEqual(m.xyzBushingDamping(1), [0.5, 0.5, 0.5]);
    assert.throws(() => m.xyzBushingDamping(2), RangeError);
    const spring = m.addBodySpring(4, 0, { stiffness: 100, damping: 0.5, rest: 0.125 });
    assert.deepEqual(m.bodySpringLaw(spring), { stiffness: 100, damping: 0.5, rest: 0.125 });
    assert.throws(() => m.bodySpringLaw(0), RangeError);
    assert.throws(() => m.copyBodyLoad(9), RangeError);
    const copied = await build(rows[0], true);
    const added = await build(rows[0], true);
    assert.equal(copied.copyBodyLoad(1), 2);
    added.addXyzBodyBushing(2, 0, {
        frame: { position: [0.1, -0.1, -0.2], rotation: [Math.cos(0.2), 0, 0, Math.sin(0.2)] },
        forceX: { points: [[-1, 100], [1, -100]], extrapolate: true },
        forceY: { points: [[-0.02, 3], [0.02, -3]] },
        forceZ: { points: [[-0.5, 30], [-0.3, 10], [-0.2, 0]], extrapolate: true },
        damping: [0.5, 0.5, 0.5],
    });
    for (let i = 0; i < 5; i++) {
        copied.step(2e-3);
        added.step(2e-3);
    }
    assert.deepEqual(state(copied), state(added));
    // The copies of a bushing count against the table budget of the mesh.
    const big = await build(rows[0], false);
    const table = { points: Array.from({ length: 4096 }, (_, i) => [i * 1e-4 - 0.2, 10 * Math.sin(i)]) };
    const first = big.addXyzBodyBushing(1, 0, { forceX: table, forceY: table, forceZ: table });
    for (let i = 0; i < 20; i++) big.copyBodyLoad(first);
    assert.throws(() => big.copyBodyLoad(first), RangeError);
    assert.equal(big.copyBodyLoad(0), 23);
}
console.log("fea_xyz_body_bushing.mjs: ok");
