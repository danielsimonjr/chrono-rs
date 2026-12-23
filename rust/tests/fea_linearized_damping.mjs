// The damping Jacobian in the linearized implicit Euler step of the mixed mesh through WebAssembly: the fixture of
// fea_linearized_damping.rs (src/tests/rust/fea-linearized-damping.sh), the compiled steps at 1 ms and 0.1 ms, the
// option setConsistentDamping and its refusals.
// Tolerances as in fea_linearized_damping.rs: 1e-11 on the states of the plain runs, 3e-7 on those of the stiff
// runs, whose backward differences magnify each last bit of a 40 N spring force by 1e8.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../web/chrono.mjs";

const PLAIN_TOL = 1e-11;
const STIFF_TOL = 3e-7;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = await read("fea-linearized-damping.csv");
const initial = (await read("fea-mixed-loads.csv")).filter(r => r[0] === 1 && r[1] < 5);

async function build(stiff) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    for (const r of initial) {
        const [kind, np, nv] = r[2] === 4 ? ["xyzrot", 7, 6] : ["xyz", 3, 3];
        assert.equal(mesh.addNode(kind, { x: r.slice(3, 3 + np), v: r.slice(3 + np, 3 + np + nv) }), r[1]);
    }
    mesh.setMass(0, 2, [[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04]]);
    mesh.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    const at = [[-0.1, -0.1, 0], [0.1, -0.1, 0], [-0.1, 0.1, 0]];
    const c = [[200, 1, 0.25], [300, 2, 0.1], [400, 3, 0.31]];
    for (let i = 0; i < 3; i++) {
        mesh.addBodySpring(1 + i, 0, { stiffness: c[i][0], damping: c[i][1], rest: c[i][2], stiff: i === 1 && stiff, application: at[i] });
    }
    return mesh;
}

const state = mesh => [0, 1, 2, 3, 4].flatMap(n => {
    const { x, v } = mesh.node(n, n === 0 ? "xyzrot" : "xyz");
    return [...x, ...v];
});
const largest = (a, b) => a.reduce((m, x, i) => Math.max(m, Math.abs(x - b[i])), 0);

const finals = [];
for (let run = 0; run < 4; run++) {
    const mesh = await build(run % 2 === 0);
    const [dt, steps, every] = run < 2 ? [1e-3, 60, 1] : [1e-4, 600, 10];
    const expected = rows.filter(r => r[0] === run);
    assert.equal(expected.length, 60);
    let worst = 0;
    for (let step = 1; step <= steps; step++) {
        mesh.step(dt);
        if (step % every === 0) worst = Math.max(worst, largest(state(mesh), expected[step / every - 1].slice(3)));
    }
    console.log(`run ${run}: largest error ${worst.toExponential(2)}`);
    assert.ok(worst <= (run % 2 === 0 ? STIFF_TOL : PLAIN_TOL), `${run} ${worst}`);
    finals.push(state(mesh));
}
// Compiled, the stiff and the plain spring stay 0.75 m/s or more apart at both steps, as in Chrono.
assert.ok(largest(finals[0], finals[1]) > 0.7 && largest(finals[2], finals[3]) > 0.7);

// With dt R v added the difference falls with the step.
let previous = Infinity;
for (const [dt, steps] of [[1e-3, 60], [1e-4, 600]]) {
    const run = async stiff => {
        const mesh = await build(stiff);
        mesh.setConsistentDamping(true);
        for (let i = 0; i < steps; i++) mesh.step(dt);
        return state(mesh);
    };
    const difference = largest(await run(true), await run(false));
    assert.ok(difference * 8 < previous && difference < 200 * dt, `${dt} ${difference}`);
    previous = difference;
}

// Refusals keep the setting: a value other than a boolean, and the raw export above 1 or without a mesh.
{
    const mesh = await build(true);
    mesh.setConsistentDamping(true);
    for (const bad of [1, "true", undefined]) assert.throws(() => mesh.setConsistentDamping(bad), RangeError);
    const { instance } = await WebAssembly.instantiate(module).then(i => ({ instance: i }));
    const raw = instance.exports;
    assert.equal(raw.fea_step_consistent_damping(1), 0);
    assert.equal(raw.fea_step_new(0, 0, -9.81), 1);
    assert.equal(raw.fea_step_consistent_damping(2), 0);
    assert.equal(raw.fea_step_consistent_damping(1), 1);
    assert.equal(raw.fea_step_consistent_damping(0), 1);
    // The setting held through the refused calls: the stiff run with it on falls on the documented steps.
    const on = await build(true);
    on.setConsistentDamping(true);
    assert.throws(() => on.setConsistentDamping(2), RangeError);
    const off = await build(true);
    on.step(1e-3);
    off.step(1e-3);
    assert.ok(largest(state(on), state(off)) > 1e-6);
}
console.log("fea_linearized_damping.mjs: ok");
