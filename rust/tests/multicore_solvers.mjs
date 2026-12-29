// Replays src/tests/rust/multicore-solvers.sh (every ChSolverMulticore* on
// the Schur problem of one compiled multicore NSC step) against the packaged
// Wasm API, with the limits of the export.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { buildMulticoreContacts, createMulticoreSystem, solveMulticoreContacts } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-solvers.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 3669);
// Error relative to the largest impulse of a run, declared before any
// comparison; the native replay is bit for bit.
const TOL = 1e-12;
const modes = ["normal", "sliding", "spinning"];
const solvers = ["apgd", "apgdref", "bb", "spgqp", "jacobi", "gauss-seidel", "cg", "minres"];
let worst = 0, runs = 0;
const problems = [0, 1, 2].map(p => {
    const mine = tag => rows.filter(r => r[0] === tag && r[1] === p);
    const [head] = mine(0);
    return {
        mode: modes[head[2]], dof: head[4], tolSpeed: head[6],
        contacts: mine(1).map(r => r.slice(3, 7)),
        dt: mine(2).map(r => r.slice(2, 5)), mInvD: mine(3).map(r => r.slice(2, 5)),
        e: mine(4).map(r => r[3]), r: mine(4).map(r => r[4]),
        runs: mine(5), history: mine(6),
    };
});
for (const p of problems) {
    for (const row of p.runs) {
        const solver = solvers[row[2]];
        const out = await solveMulticoreContacts(wasm, { ...p, solver, iterations: row[3] });
        const expect = row.slice(7);
        const scale = Math.max(1e-30, ...expect.map(Math.abs));
        const error = Math.max(...expect.map((v, i) => Math.abs(out.gamma[i] - v))) / scale;
        assert.ok(error <= TOL, `${p.mode} ${solver} ${row[3]}: ${error}`);
        assert.equal(out.iterations, row[4]);
        const close = (a, b) => a === b || Math.abs(a - b) <= TOL * Math.abs(b);
        assert.ok(close(out.residual, row[5]) && close(out.objective, row[6]), `${p.mode} ${solver} ${row[3]}`);
        if (row[3] === 100) {
            const hist = p.history.filter(h => h[2] === row[2]);
            assert.equal(out.maxdHist.length, hist.length);
            hist.forEach((h, k) => assert.ok(close(out.maxdHist[k], h[4]) && close(out.maxDeltaLambdaHist[k], h[5])));
        }
        worst = Math.max(worst, error);
        runs++;
    }
}
assert.equal(runs, 72);

// The same scalar and duplicate-row Schur systems as utest_MCORE_minres.
for (const a of [1, 1e200, 1e-200, 2, 107, 0]) {
    const tolSpeed = a === 2 || a === 107 ? 0 : TOL;
    const out = await solveMulticoreContacts(wasm, {
        solver: "minres", mode: "normal", iterations: 5, tolSpeed, dof: 1,
        contacts: [[0,0,0,0]], dt: [[0,0,1]], mInvD: [[0,0,a]], e: [0], r: [1],
    });
    const actual = Math.abs(1 - a*out.gamma[0]);
    assert.ok(Number.isFinite(out.gamma[0]) && Math.abs(out.residual - actual) <= TOL);
    assert.deepEqual([...out.maxdHist], [out.residual]);
    assert.equal(out.iterations, a === 0 || a === 107 ? 5 : 0);
    if (a === 0) assert.equal(out.gamma[0], 0);
    else if (a === 107) assert.ok(actual > 0 && out.residual === actual);
    else assert.ok(actual <= tolSpeed);
}
for (const initial of [0, 2]) {
    const p = {
        solver: "minres", mode: "normal", iterations: 5, tolSpeed: TOL, dof: 1,
        contacts: [[0,0,0,0],[0,0,0,0]], dt: [[0,0,1],[1,0,1]], mInvD: [[0,0,1],[0,1,1]],
        e: [0,0], gamma: [initial,-initial],
    };
    const failed = await solveMulticoreContacts(wasm, { ...p, r: [1,-1] });
    assert.deepEqual([...failed.gamma], p.gamma);
    assert.deepEqual([failed.iterations, failed.performed, failed.residual], [5,1,1]);
    assert.deepEqual([...failed.maxdHist], [1]);
    const solved = await solveMulticoreContacts(wasm, { ...p, r: [1,1] });
    assert.ok(solved.residual < TOL && Math.abs(solved.gamma[0] + solved.gamma[1] - 1) < TOL);
}

// Stages below the layout from a start of 0.01: SetR, sub-block products.
for (const row of rows.filter(r => r[0] === 10)) {
    const p = problems[row[1]];
    const stage = modes[row[3]];
    const keep = (row[3] === 0 ? 1 : 3) * p.contacts.length;
    const r = p.r.map((v, i) => (i < keep ? v : 0));
    const out = await solveMulticoreContacts(wasm, { ...p, r, stage, solver: solvers[row[2]], iterations: 10, gamma: new Float64Array(p.e.length).fill(0.01) });
    const expect = row.slice(7);
    const scale = Math.max(1e-30, ...expect.map(Math.abs));
    expect.forEach((v, i) => assert.ok(Math.abs(out.gamma[i] - v) <= TOL * scale, `${p.mode} ${stage} ${solvers[row[2]]}`));
    assert.equal(out.iterations, row[4]);
}

// ChConstraintRigidRigid rows from the contacts and bodies of each step:
// D^T, M^-1 D, R_full, b and M_invk as compiled, then the same APGD result.
for (const [p, problem] of problems.entries()) {
    const mine = tag => rows.filter(r => r[0] === tag && r[1] === p);
    const [head] = mine(0);
    const frictions = mine(1);
    const contacts = mine(7).map((r, i) => ({
        bodies: [r[3], r[4]], pointA: r.slice(5, 8), pointB: r.slice(8, 11), normal: r.slice(11, 14), depth: r[14],
        friction: frictions[i].slice(3, 6), cohesion: frictions[i][6], compliance: r.slice(16, 20),
    }));
    const bodies = mine(8).map(r => ({
        position: r.slice(3, 6), rotation: r.slice(6, 10), active: r[10] === 1, inverseMass: r[11],
        inverseInertia: r.slice(12, 21), velocity: r.slice(21, 27), hf: r.slice(27, 33),
    }));
    const built = await buildMulticoreContacts(wasm, {
        mode: problem.mode, contacts, bodies, dt: head[7], alpha: head[8], recoverySpeed: head[9],
    });
    const same = (a, b, what) => {
        assert.equal(a.length, b.length, what);
        a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) <= TOL * Math.abs(b[i]), `${what} ${i}: ${x} ${b[i]}`));
    };
    same(built.dt.flat(), problem.dt.flat(), "D^T");
    same(built.mInvD.flat(), problem.mInvD.flat(), "M^-1 D");
    same(built.r, problem.r, "R_full");
    same(built.e, problem.e, "E");
    same(built.b, mine(4).map(r => r[5]), "b");
    same(built.freeVelocity, mine(8).flatMap(r => r.slice(33, 39)), "M_invk");
    // CalculateContactForces with the impulses of APGD after 100 iterations.
    const gamma = problem.runs.find(r => r[2] === 0 && r[3] === 100).slice(7);
    const withForces = await buildMulticoreContacts(wasm, {
        mode: problem.mode, contacts, bodies, dt: head[7], alpha: head[8], recoverySpeed: head[9], gamma,
    });
    same(withForces.contactForces, mine(9).flatMap(r => r.slice(3, 9)), "Fc");
    await assert.rejects(buildMulticoreContacts(wasm, { mode: problem.mode, contacts, bodies, dt: head[7], gamma: gamma.slice(1) }));
    const chained = await solveMulticoreContacts(wasm, { ...problem, ...built, iterations: 10 });
    const direct = await solveMulticoreContacts(wasm, { ...problem, iterations: 10 });
    assert.deepEqual([...chained.gamma], [...direct.gamma]);
}
// Limits of the build: 2048 contacts on 4096 bodies, then one more of each.
{
    const unit = { rotation: [1, 0, 0, 0], inverseMass: 1, inverseInertia: [1, 0, 0, 0, 1, 0, 0, 0, 1], velocity: [0, 0, -1, 0, 0, 0], hf: [0, 0, -0.01, 0, 0, 0] };
    const bodies = Array.from({ length: 4096 }, (_, i) => ({ ...unit, position: [i, 0, 0] }));
    const contacts = Array.from({ length: 2048 }, (_, i) => ({
        bodies: [2 * i, 2 * i + 1], pointA: [2 * i, 0, 0], pointB: [2 * i + 1, 0, 0], normal: [1, 0, 0], depth: -1e-3, friction: [0.5, 0, 0],
    }));
    const big = await buildMulticoreContacts(wasm, { contacts, bodies, dt: 1e-3 });
    assert.equal(big.r.length, 3 * 2048);
    await assert.rejects(buildMulticoreContacts(wasm, { contacts: [...contacts, contacts[0]], bodies, dt: 1e-3 }));
    await assert.rejects(buildMulticoreContacts(wasm, { contacts, bodies: [...bodies, bodies[0]], dt: 1e-3 }));
    await assert.rejects(buildMulticoreContacts(wasm, { contacts: [{ ...contacts[0], bodies: [0, 0] }], bodies, dt: 1e-3 }));
    await assert.rejects(buildMulticoreContacts(wasm, { contacts, bodies: [{ ...bodies[0], rotation: [1, 1, 0, 0] }], dt: 1e-3 }));
}

// Rejections: stage above the layout, bad sizes, unsorted entries, limits.
const base = problems[0];
await assert.rejects(solveMulticoreContacts(wasm, { ...base, stage: "spinning" }));
await assert.rejects(solveMulticoreContacts(wasm, { ...base, e: base.e.slice(1) }));
await assert.rejects(solveMulticoreContacts(wasm, { ...base, dt: [...base.dt].reverse() }));
await assert.rejects(solveMulticoreContacts(wasm, { ...base, iterations: 10001 }));
await assert.rejects(solveMulticoreContacts(wasm, { ...base, solver: "pdip" }));

// Largest accepted problem: 2048 sliding contacts, 2^18 entries per matrix,
// with Jacobi building N, then one entry above the limit.
{
    const nc = 2048, rowsN = 3 * nc, dof = 6 * 4096;
    // 42 or 43 distinct sorted columns per row, 2^18 entries in all.
    const dt = [];
    for (let i = 0; i < rowsN; i++) {
        const width = i < (1 << 18) - 42 * rowsN ? 43 : 42;
        const cols = Array.from({ length: width }, (_, c) => (7 * i + c) % dof).sort((a, b) => a - b);
        for (const c of cols) dt.push([i, c, 1e-3]);
    }
    assert.equal(dt.length, 1 << 18);
    const mInvD = dt.map(([i, j, v]) => [j, i, v]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const problem = {
        mode: "sliding", dof, contacts: Array.from({ length: nc }, () => [0.5, 0, 0, 0]),
        dt, mInvD, e: new Float64Array(rowsN).fill(1e-3), r: new Float64Array(rowsN).fill(-1e-3),
    };
    let memory;
    const instantiate = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        const result = await instantiate(...args);
        memory = (result.exports ?? result.instance.exports).memory;
        return result;
    };
    const out = await solveMulticoreContacts(wasm, { ...problem, solver: "jacobi", iterations: 2 });
    WebAssembly.instantiate = instantiate;
    assert.equal(out.gamma.length, rowsN);
    assert.ok(memory.buffer.byteLength < 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
    assert.ok(!dt.some(([i, j]) => i === rowsN - 1 && j === dof - 1));
    await assert.rejects(solveMulticoreContacts(wasm, { ...problem, dt: [...dt, [rowsN - 1, dof - 1, 0]] }));
}
// CG past its restart at 100 iterations (multicore-cg-restart.csv): the
// problem of a createMulticoreSystem step on a lattice of 100 spheres of
// alternating mass, solved by CG for each limit from zero.
{
    const cg = (await readFile(new URL("multicore-cg-restart.csv", import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    const [head, ...results] = cg;
    assert.equal(head[0], 0);
    assert.deepEqual(results.map(r => r[3]), [100, 101, 150, 400]);
    const f32 = Math.fround;
    const balls = [];
    for (let k = 0; k < 4; ++k)
        for (let j = 0; j < 5; ++j)
            for (let i = 0; i < 5; ++i) {
                const mass = (i + j + k) % 2 ? 1e4 : 1;
                const moment = .4 * mass * .1 * .1;
                balls.push({
                    mass, inertia: [moment, moment, moment], position: [.2 * i, .2 * j, .0995 + .199 * k], velocity: [0, 0, -.1 * k],
                    shapes: [{ type: "sphere", size: [.1], material: { friction: f32(.4) } }],
                });
            }
    const floor = { fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material: { friction: f32(.6) } }] };
    for (const row of results) {
        const sim = await createMulticoreSystem(wasm, {
            gravity: [2.5, .4, -9.81], envelope: .005, mode: "sliding", iterations: { normal: 0, sliding: row[3], spinning: 0 },
            bilateralIterations: 0, solver: "cg", compiledQuirks: true, bodies: [floor, ...balls],
        });
        const out = sim.step(head[7]);
        assert.equal(out.contacts, head[3]);
        assert.equal(out.residual, row[5]);
        const gamma = sim.impulses();
        const expect = row.slice(7);
        assert.equal(gamma.length, expect.length);
        const scale = Math.max(1e-30, ...expect.map(Math.abs));
        const error = Math.max(...expect.map((v, i) => Math.abs(gamma[i] - v))) / scale;
        assert.ok(error <= TOL, `cg ${row[3]}: ${error}`);
        worst = Math.max(worst, error);
        runs++;
    }
}
console.log(`multicore solvers: ${runs} solves, largest relative error ${worst}`);
