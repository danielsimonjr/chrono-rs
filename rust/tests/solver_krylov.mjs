// Replays solver-krylov.csv (ChSolverGMRES, ChSolverBiCGSTAB, ChSolverMINRES)
// through Wasm with the tolerances of solver_krylov.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVariables, createDescriptor } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(process.argv[3] ?? new URL("solver-krylov.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 504);

const wave = (i, seed) => ((7 * i + 3 * seed) % 11) / 8 - 5 / 8;

// Build problem `id` as solver-krylov.sh does.
async function problem(id) {
    const variables = [], constraints = [], blocks = [];
    const add = async (dof, mass, seed, diagonal) => {
        const v = await createVariables(module, { dof, diagonal });
        if (diagonal) v.setMass(Array.from({ length: dof }, (_, i) => mass * (1 + 0.5 * i)));
        else {
            const m = new Array(dof * dof).fill(0);
            for (let i = 0; i < dof; i++) {
                m[i * dof + i] = mass * (1 + 0.25 * i);
                if (i + 1 < dof) m[i * dof + i + 1] = m[(i + 1) * dof + i] = 0.05 * mass * wave(i, seed);
            }
            v.setMass(m);
        }
        v.setState(Array.from({ length: dof }, (_, i) => 0.1 * wave(i, seed + 1)));
        v.setForce(Array.from({ length: dof }, (_, i) => wave(i, seed + 2)));
        variables.push(v);
        return variables.length - 1;
    };
    const row = (a, b, seed, bias, compliance) => {
        const side = (id, s) => Array.from({ length: variables[id].dof }, (_, i) => wave(i, s));
        constraints.push({ variables: [a, b], jacobian: [side(a, seed), side(b, seed + 5)], bias, compliance,
            lambda: 0.25 * wave(seed, 3) });
        return constraints[constraints.length - 1];
    };
    if (id === 0) {
        const b = [];
        for (let i = 0; i < 4; i++) b.push(await add(3, 1 + i, i, false));
        for (let j = 0; j < 4; j++)
            for (let k = 0; k < 2; k++) {
                const r = row(b[j], b[(j + 1) % 4], 2 * j + k, 0.1 * wave(j, k), 0);
                const x = Number(k === 0), y = Number(k === 1), sign = k === 1 ? 1 : -1;
                r.jacobian = [[x, y, 0.3 * sign * (1 + 0.1 * j)], [-x, -y, 0.2 * -sign * (1 + 0.2 * j)]];
            }
        for (let k = 0; k < 2; k++) {
            const first = constraints[k];
            row(b[0], b[1], 9 + k, first.bias, 0).jacobian = first.jacobian;
        }
    } else if (id === 1) {
        const b = [await add(6, 100, 0, true)];
        variables[0].setDisabled(true);
        for (let i = 0; i < 3; i++) b.push(await add(6, 2 + i, i + 1, true));
        const normals = [[0, 0, 1], [1, 0, 0], [0, 1, 0]];
        const cross = (q, t, axis) => axis === 0 ? q[1] * t[2] - q[2] * t[1]
            : axis === 1 ? q[2] * t[0] - q[0] * t[2] : q[0] * t[1] - q[1] * t[0];
        for (let i = 0; i < 3; i++)
            for (let c = 0; c < 2; c++) {
                const x = c === 1 ? 0.4 : -0.4, y = 0.1 * (i + 1) * (c === 1 ? -1 : 1), h = 0.25;
                normals.forEach((t, k) => {
                    const r = row(b[i], b[i + 1], 6 * i + 3 * c + k, k === 0 ? -0.02 * (i + 1 + c) : 0, 0);
                    const ra = [x, y, h], rb = [x, y, -h];
                    for (let a = 0; a < 3; a++) {
                        r.jacobian[0][a] = -t[a];
                        r.jacobian[0][3 + a] = -cross(ra, t, a);
                        r.jacobian[1][a] = t[a];
                        r.jacobian[1][3 + a] = cross(rb, t, a);
                    }
                    r.unilateral = k === 0;
                });
            }
    } else if (id <= 4) {
        const compliance = id === 3 ? 1e-3 : 0;
        const body = await add(6, 3, 0, false), node = await add(3, 0.5, 1, true), shaft = await add(2, 0.2, 2, false);
        for (const [ids, seed] of [[[node, body], 1], [[shaft, node], 4]]) {
            const n = ids.reduce((s, i) => s + variables[i].dof, 0);
            const m = new Array(n * n);
            for (let r = 0; r < n; r++)
                for (let c = 0; c <= r; c++)
                    m[r * n + c] = m[c * n + r] = (r === c ? 2.5 : 0) + 0.125 * wave(r + c, seed);
            blocks.push({ variables: ids, matrix: m });
        }
        row(body, node, 0, 0.05, 0);
        row(node, shaft, 1, -0.1, compliance);
        row(shaft, body, 2, 0.02, 0);
        row(body, shaft, 3, 0.0, compliance);
        if (id === 4) {
            for (const v of variables) v.setForce(new Array(v.dof).fill(0));
            for (const r of constraints) r.bias = 0;
        }
    } else {
        const v = variables[await add(3, 1, 0, false)];
        v.setMass(id === 6 ? [-2, -2, -2, -2, 1, -2, -2, 2, 2] : [-2, -2, -2, 0, -1, 0, 0, 2, -1]);
        v.setForce(id === 6 ? [0, 0, -1] : [1, -1, 1]);
    }
    return createDescriptor(module, { variables, blocks, constraints });
}

const options = row => ({
    method: ["gmres", "bicgstab", "minres"][row[1]],
    ...(row[2] > 0 ? { maxIterations: row[2] } : {}),
    ...(row[3] > 0 ? { tolerance: row[3] } : {}),
    precondition: row[4] !== 0, warmStart: row[5] !== 0, compiledQuirks: true,
});

// The declared tolerances of solver_krylov.rs: column 10 is the change of
// the C++ unknowns when the right-hand side moves by 4 units in the last place.
const X_TOL = 1e-11, SENSITIVE = 1e-12, FACTOR = 100;
let exact = 0, loose = 0, diverged = 0, nan = 0, worst = 0;
for (const row of rows) {
    const label = row.slice(0, 6).join(",");
    const d = await problem(row[0]);
    const report = d.solveIterativeLS(options(row));
    const x = d.unknowns(), s = row[10], cpp = row.slice(11);
    assert.equal(x.length, row[6], label);
    if (row[8] < 0) {
        assert.ok(!Number.isFinite(report.error) && !report.converged, label);
        assert.equal(report.iterations, row[7], label);
        nan++;
        continue;
    }
    const dx = Math.max(...Array.from(x, (v, i) => Math.abs(v - cpp[i])));
    if (s <= SENSITIVE) {
        exact++;
        worst = Math.max(worst, dx);
        assert.ok(dx <= X_TOL, `${label} dx ${dx}`);
        assert.ok(Math.abs(report.error - row[8]) <= 1e-12 + 1e-9 * row[8], label);
        assert.equal(report.converged, row[9] !== 0, label);
        if (row[8] > 1e-9 || row[0] === 4) assert.equal(report.iterations, row[7], label);
    } else if (cpp.every(v => Math.abs(v) <= 1e6)) {
        loose++;
        assert.ok(dx <= FACTOR * s, `${label} dx ${dx} sensitivity ${s}`);
    } else {
        diverged++;
        cpp.forEach((v, i) => assert.ok(Math.abs(v) <= 1e6 || Math.abs(x[i]) > 1e6, label));
    }
}
assert.equal(exact + loose + diverged + nan, 504);
console.log(`${exact} rows within ${worst}, ${loose} rounding-limited, ${diverged} diverged, ${nan} NaN`);

// Defaults: the residual beside the C++ estimate, rejection of non-finite
// iterates, and limits.
{
    const d = await problem(0);
    const r = d.solveIterativeLS({ maxIterations: 500 });
    assert.ok(!r.converged && r.error === 0 && r.residual > 1e9);
    const quirk = (await problem(0)).solveIterativeLS({ maxIterations: 500, compiledQuirks: true });
    assert.ok(quirk.converged && quirk.error === 0 && quirk.residual > 1e9);
    const m = await problem(3);
    const before = m.unknowns();
    assert.throws(() => m.solveIterativeLS({ method: "minres" }));
    assert.deepEqual(m.unknowns(), before);
    for (const bad of [{ method: "cg" }, { maxIterations: 0 }, { maxIterations: 100001 }, { tolerance: -1 },
        { tolerance: NaN }, { restart: 0 }, { warmStart: 1 }, { extra: true }]) {
        assert.throws(() => m.solveIterativeLS(bad));
        assert.deepEqual(m.unknowns(), before);
    }
    // The largest accepted budget runs; a longer restart is refused.
    const big = m.solveIterativeLS({ method: "bicgstab", maxIterations: 100000, tolerance: 1e-300 });
    assert.equal(big.iterations > 0, true);
    assert.throws(() => m.solveIterativeLS({ restart: 100001, maxIterations: 5 }));
}
{
    // Raw instance: the basis check n (restart + 1) <= 4 Mi doubles. With
    // 131072 diagonal coordinates restart 31 fills it and stays below
    // 96 MiB; restart 32 is refused. With 1000 coordinates, restart 4193
    // is admitted but the workspace follows the dimension.
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const load = n => {
        const data = [n, 1, 0, 0, ...new Array(n).fill(0), ...Array.from({ length: n }, (_, i) => 1 + i % 7),
            ...Array.from({ length: n }, (_, i) => 2 + i % 5)];
        const offset = wasm.mesh_values(data.length) >>> 0;
        new Float64Array(wasm.memory.buffer, offset, data.length).set(data);
        assert.ok(wasm.descriptor_new(1, 0, 0, 1));
    };
    load(1000);
    assert.equal(wasm.descriptor_iterative_ls(0, 0, -1, 0, 4194), 0);
    assert.equal(wasm.descriptor_iterative_ls(0, 100001, -1, 1, 30), 0);
    assert.equal(wasm.descriptor_iterative_ls(3, 0, -1, 1, 30), 0);
    assert.ok(wasm.descriptor_iterative_ls(0, 0, -1, 0, 4193) > 0);
    assert.ok(wasm.descriptor_iterative_ls(1, 100000, 1e-300, 1, 30) > 0);
    load(131072);
    const bytes = wasm.memory.buffer.byteLength;
    assert.equal(wasm.descriptor_iterative_ls(0, 31, -1, 0, 32), 0);
    assert.ok(wasm.descriptor_iterative_ls(0, 31, -1, 0, 31) > 0);
    const grown = wasm.memory.buffer.byteLength;
    assert.ok(grown < 96 << 20 && grown - bytes > 30 << 20, `${bytes} ${grown}`);
    // Repeated calls reuse the freed workspace.
    for (let i = 0; i < 3; i++) assert.ok(wasm.descriptor_iterative_ls(0, 31, -1, 0, 31) > 0);
    assert.equal(wasm.memory.buffer.byteLength, grown);
}
{
    // One coordinate admits restart 4 Mi - 1 under the basis check. The
    // workspace follows the dimension, so memory does not grow. Counts of
    // 2^32 - 1 are refused without wrapping.
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const data = [1, 1, 0, 0, 0, 2, 3];
    const offset = wasm.mesh_values(data.length) >>> 0;
    new Float64Array(wasm.memory.buffer, offset, data.length).set(data);
    assert.ok(wasm.descriptor_new(1, 0, 0, 1));
    const bytes = wasm.memory.buffer.byteLength;
    assert.ok(wasm.descriptor_iterative_ls(0, 0, -1, 0, 4194303) > 0);
    assert.ok(wasm.memory.buffer.byteLength - bytes < 1 << 20, `${wasm.memory.buffer.byteLength - bytes}`);
    assert.equal(wasm.descriptor_iterative_ls(0, 0, -1, 0, 4194304), 0);
    for (const method of [0, 1, 2]) {
        assert.equal(wasm.descriptor_iterative_ls(method, 4294967295, -1, 1, 30), 0);
        assert.equal(wasm.descriptor_iterative_ls(method, 0, -1, 1, 4294967295), 0);
        assert.equal(wasm.descriptor_iterative_ls(method, 0, -1, 4294967295, 30), 0);
    }
}
{
    // The two unit masses and rigid row from utest_CH_iterative_solver_ls.
    const variables = [];
    for (const state of [7, -3]) {
        const v = await createVariables(module, { dof: 1 });
        v.setMass([1]);
        v.setState([state]);
        v.setForce([0]);
        variables.push(v);
    }
    const constraints = [{ variables: [0, 1], jacobian: [[1], [-1]], bias: 1, lambda: 5 }];
    const d = await createDescriptor(module, { variables, constraints });
    const before = d.unknowns();
    assert.throws(() => d.solveIterativeLS({ method: "bicgstab" }));
    assert.deepEqual(d.unknowns(), before);
    assert.ok(d.solveIterativeLS({ method: "gmres" }).converged);
    const expected = [-0.5, 0.5, 0.5];
    d.unknowns().forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-13));
}
console.log("solver_krylov.mjs passed");
