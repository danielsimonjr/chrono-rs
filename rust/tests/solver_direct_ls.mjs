// Replays solver-direct-ls.sh through the Wasm module, like solver_direct_ls.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createComplexDirectSolver, createDescriptor, createVariables, solverTypes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const load = name => readFile(new URL(name, import.meta.url), "utf8");
const reference = (await load("solver-direct-ls.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const text = Object.fromEntries((await load("solver-direct-ls.txt")).split("@@ ").slice(1)
    .map(s => [s.slice(0, s.indexOf("\n")), s.slice(s.indexOf("\n") + 1)]));
const lines = kind => reference.filter(l => l[0] === kind);
const TOLERANCE = 1e-12;
let samples = 0, worst = 0;
function close(got, expected, what) {
    assert.equal(got.length, expected.length, what);
    got.forEach((v, k) => {
        const error = Math.abs(v - expected[k]) / Math.max(1, Math.abs(expected[k]));
        assert.ok(error <= TOLERANCE, `${what}: ${v} and ${expected[k]}`);
        samples++;
        worst = Math.max(worst, error);
    });
}
const stable = log => log.split("\n").filter(l => !l.includes("timer"))
    .map(l => l.includes("|residual| = ") ? l.slice(0, l.indexOf("|residual| = ") + 13) : l).join("\n");
const wave = (i, s) => ((7 * i + 3 * s) % 11 - 5) / 8;
const range = n => Array.from({ length: n }, (_, i) => i);

async function problem(p) {
    const variables = [];
    for (const i of range(3)) {
        const v = await createVariables(module, { dof: 3, diagonal: true });
        v.setMass(range(3).map(j => 1 + i + 0.5 * j));
        v.setForce(range(3).map(j => wave(j, i + 2)));
        variables.push(v);
    }
    const on = range(p === 4 ? 3 : 2), n = 3 * on.length;
    const matrix = range(n * n).map(k => {
        const r = Math.floor(k / n), c = k % n;
        return r === c ? 2 + 0.1 * r : 0.1 * wave(r + c, 1) + (c > r ? 0.05 : 0);
    });
    const constraints = range(p === 1 ? 5 : 4).map(r => {
        const copy = r === 3 && (p === 2 || p === 3), clear = r === 3 && p === 5, s = copy ? 2 : r;
        return { variables: [s % 3, (s + 1) % 3], bias: clear ? 0 : 0.1 * wave(s, 3) + (copy && p === 3 ? 0.2 : 0),
            compliance: r === 1 ? 1e-3 : 0, jacobian: [0, 5].map(k => range(3).map(j => clear ? 0 : wave(j, s + k))) };
    });
    return createDescriptor(module, { variables, blocks: [{ variables: on, matrix }], constraints });
}
// Move a system into the descriptor of the solver.
async function replace(target, p) {
    const source = await problem(p), draft = target.beginEdit();
    draft.variables = source.variables();
    draft.constraints = source.constraints();
    draft.blocks = [source.block(0)];
    draft.endInsertion();
}
const image = ({ size, entries }, x) => {
    const y = new Array(size).fill(0);
    for (const [i, j, v] of entries) y[i] += v * x[j];
    return y;
};

const sequences = [["SPARSE_LU", false, true, false, 1, 0.9], ["SPARSE_LU", true, true, false, 1, 0.9],
    ["SPARSE_LU", false, false, true, 0.5, 0.75], ["SPARSE_LU", true, false, false, 1, 0.5],
    ["SPARSE_QR", false, true, false, 1, 0.9], ["SPARSE_QR", true, false, false, 0.25, 0]];
for (const [s, [type, lock, learner, permutation, factor, sparsity]] of sequences.entries()) {
    const system = await problem(0);
    let ns = 0n;
    const solver = system.createDirectSolver({ type, now: () => (ns += 1000n) });
    solver.lockSparsityPattern(lock);
    solver.useSparsityPatternLearner(learner);
    solver.usePermutationVector(permutation);
    solver.setConditioningFactor(factor);
    solver.setSparsityEstimate(sparsity);
    solver.setVerbose(true);
    for (const line of lines(1).filter(l => l[1] === s)) {
        const [, , step, p] = line, what = `sequence ${s} step ${step}`;
        if (step === 6) solver.forceSparsityPatternUpdate();
        await replace(system, p);
        const report = solver.setup(line[4] === 1);
        let log = solver.log();
        assert.equal(report.ok, line[5] === 1, what);
        assert.equal(solver.setupCalls(), line[6], what);
        assert.deepEqual([solver.matrix().size, solver.matrix().entries.length], line.slice(8, 10), what);
        if (report.ok) {
            const n = report.size, singular = [2, 3, 5].includes(p);
            solver.solve();
            log += solver.log();
            assert.deepEqual([n, report.nonzeros], line.slice(10, 12));
            if (report.reserved !== null) assert.equal(report.reserved, Math.trunc(n * (sparsity ? 1 - sparsity : 1 - 0.9)));
            assert.equal(solver.rankDeficient(), singular, what);
            close(image(solver.matrix(), solver.solution()), line.slice(13 + n, 13 + 2 * n), what);
            const states = [...system.state(), ...system.multipliers()], after = line.slice(13 + 2 * n);
            if (singular) close(states.slice(0, 9), after.slice(0, 9), what);
            else {
                close(solver.solution(), line.slice(13, 13 + n), what);
                close(states, after, what);
            }
            assert.ok(solver.residualNorm() < 1 && solver.computationInfo() === "Success");
        } else {
            assert.equal(solver.computationInfo(), "NumericalIssue");
            const before = system.unknowns();
            assert.throws(() => solver.solve());
            assert.deepEqual(system.unknowns(), before);
        }
        assert.equal(solver.solveCalls(), line[7], what);
        assert.equal(stable(log), text[`log ${s} ${step}`], what);
    }
    // One microsecond for each phase of the replay clock.
    assert.ok(Math.abs(solver.times().setupAssembly - 1e-6 * solver.setupCalls()) < 1e-12);
    assert.ok(Math.abs(solver.times().setupSolverCall - 1e-6 * solver.setupCalls()) < 1e-12);
    assert.ok(solver.times().solveAssembly >= 2e-6 * solver.solveCalls() - 1e-12);
    assert.ok(Math.abs(solver.times().solveSolverCall - 1e-6 * solver.solveCalls()) < 1e-12);
    solver.resetTimers();
    assert.deepEqual(Object.values(solver.times()), [0, 0, 0, 0]);
}

// SetupCurrent and SolveCurrent.
for (const kind of [0, 1]) {
    const system = await problem(0), solver = system.createDirectSolver({ type: ["SPARSE_LU", "SPARSE_QR"][kind] });
    solver.setVerbose(true);
    solver.setCompiledQuirks(true);
    assert.throws(() => solver.setupCurrent());
    solver.setMatrix(13, system.assemble().entries);
    const b = range(13).map(i => 0.1 * (i + 1));
    solver.setRhs(b);
    for (const [call, line] of lines(2).filter(l => l[1] === kind).entries()) {
        const report = solver.setupCurrent(line[2] === 1);
        let log = solver.log();
        solver.solveCurrent();
        log += solver.log();
        assert.deepEqual([solver.setupCalls(), solver.solveCalls(), report.size, report.nonzeros], line.slice(4, 8));
        assert.equal(report.analyzed, call !== 1);
        close(solver.solution(), line.slice(8), "current");
        assert.equal(stable(log), text[`current ${kind} ${call}`]);
    }
    assert.deepEqual(Array.from(solver.rhs()), b);
    solver.setCompiledQuirks(false);
    solver.setupCurrent(false);
    assert.equal(solver.log(), "  Solver setup [3] n = 13  nnz = 91\n");
    assert.equal(solver.errorMessage(), "computation was successful");
}

// An empty descriptor, then a direct matrix changing from nonempty to empty and back.
{
    const system = await createDescriptor(module), solver = system.createDirectSolver();
    solver.enableWrite(true, "0", "out");
    const report = solver.setup(false);
    assert.deepEqual([report.ok, report.size, report.nonzeros], [true, 0, 0]);
    solver.solve();
    assert.equal(solver.solution().length, 0);
    assert.equal(solver.residualNorm(), 0);
    assert.deepEqual(Object.values(solver.files()), ["", "", "", ""]);
    for (const coefficient of [2, 0, 3]) {
        const size = coefficient ? 1 : 0;
        solver.setMatrix(size, size ? [[0, 0, coefficient]] : []);
        solver.setRhs(size ? [6] : []);
        const result = solver.setupCurrent(false);
        assert.deepEqual([result.ok, result.analyzed, result.size], [true, true, size]);
        solver.solveCurrent();
        assert.deepEqual(Array.from(solver.solution()), size ? [6 / coefficient] : []);
        if (size === 0) {
            solver.setRhs([1]);
            assert.throws(() => solver.solveCurrent());
        }
    }
    assert.deepEqual([solver.setupCalls(), solver.solveCalls()], [4, 4]);
    assert.throws(() => solver.setMatrix(0, [[0, 0, 1]]));
    const qr = system.createDirectSolver({ type: "SPARSE_QR" });
    assert.throws(() => qr.setMatrix(0, []));
    assert.throws(() => qr.setup());
}

// Settings, refused inputs and the null pivots.
{
    const system = await problem(5), solver = system.createDirectSolver();
    const defaults = { lock: false, learner: true, sparsity: 0.9, symmetry: "GENERAL", permutation: false, rhsSparsity: false,
        nullPivotThreshold: null, conditioningFactor: 1, verbose: false };
    assert.deepEqual(solver.settings(), defaults);
    for (const bad of [() => solver.setSparsityEstimate(1.1), () => solver.setConditioningFactor(0),
        () => solver.setMatrixSymmetryType("ODD"), () => solver.enableNullPivotDetection(true, -1),
        () => solver.lockSparsityPattern(1), () => solver.setMatrix(2, [[2, 0, 1]]), () => solver.setRhs([NaN]),
        () => solver.solve(), () => solver.solveCurrent(), () => solver.readArchive("{}"),
        () => system.createDirectSolver({ type: "MUMPS" })]) assert.throws(bad);
    assert.deepEqual(solver.settings(), defaults);
    solver.setMatrixSymmetryType("SYMMETRIC_INDEF");
    solver.leverageRhsSparsity(true);
    assert.equal(solver.settings().symmetry, "SYMMETRIC_INDEF");
    solver.enableNullPivotDetection(true, 1e-12);
    assert.equal(solver.setup().ok, false);
    assert.deepEqual(solver.nullPivots(), [12]);
    for (const _ of range(3)) system.createDirectSolver();
    assert.throws(() => system.createDirectSolver());
}

// Files, archives, types.
{
    const system = await problem(0), solver = system.createDirectSolver();
    solver.enableWrite(true, "7", "out");
    solver.setup();
    solver.solve();
    const files = solver.files();
    assert.deepEqual(Object.keys(files), ["A", "F", "b", "x"].map(n => `out/LS_7_${n}.dat`));
    for (const n of ["A", "F", "b"]) assert.equal(files[`out/LS_7_${n}.dat`], text[`LS ${n}`]);
    const numbers = s => s.trim().split("\n").map(Number);
    numbers(files["out/LS_7_x.dat"]).forEach((v, k) => assert.ok(Math.abs(v - numbers(text["LS x"])[k]) < 1e-11));
    const dump = system.writeMatrices();
    for (const n of ["Z1", "Z2", "rhs1", "rhs2"]) assert.equal(dump[n], text[n]);
    const qr = system.createDirectSolver({ type: "SPARSE_QR" });
    for (const [s, k] of [[solver, 0], [qr, 1]]) {
        const json = await load(`solver-direct-ls-${k}.json`);
        s.readArchive(json);
        assert.deepEqual(JSON.parse(s.archiveJSON()), JSON.parse(json));
    }
    assert.deepEqual(Object.values(qr.settings()), [true, false, 0.9, "GENERAL", true, true, null, 1, true]);
    const types = await solverTypes(module);
    assert.deepEqual(types.map(t => t.name), text.types.trim().split("\n"));
    assert.equal(types.length, lines(6)[0][1]);
    for (const [, t, ...flags] of lines(3)) {
        const { isIterative, isDirect, solveRequiresMatrix } = types[t];
        assert.deepEqual([isIterative, isDirect, isIterative, isDirect, solveRequiresMatrix].map(Number), flags);
    }
}
for (const [, p, assembled, printed] of lines(4)) {
    const system = await problem(p), n = system.activeDofs + system.activeConstraints;
    const norms = system.checkSolution(range(n).map(i => 0.1 * (i + 1)));
    assert.ok(Math.abs(norms.assembled / assembled - 1) < 1e-14 && Math.abs(norms.products / printed - 1) < 1e-5);
    assert.throws(() => system.checkSolution([1]));
}

// Complex solvers.
for (const line of lines(5)) {
    const [, kind, c] = line, n = 5, entries = [];
    if (kind === 0 && c === 1) continue; // Eigen divides by a pivot of rounding error.
    for (const r of range(n)) for (const k0 of range(n)) {
        const k = c === 1 && k0 === 3 ? 1 : k0;
        if (c === 2 && (r === 3 || k === 3)) continue;
        if (r === k) entries.push([r, k0, 3 + 0.2 * r, 0.5 - 0.1 * r]);
        else if ((r + k) % 3 === 1) entries.push([r, k0, wave(r + 2 * k, 1), wave(r + k, 4)]);
    }
    const b = [2, 7].map(s => range(n).map(i => wave(i, s)));
    const solver = await createComplexDirectSolver(module, { type: ["LU", "QR"][kind], verbose: true, compiledQuirks: true });
    assert.throws(() => solver.setup());
    solver.setMatrix(n, entries.filter(e => e[2] !== 0 || e[3] !== 0));
    assert.throws(() => solver.solve(...b));
    assert.equal(solver.setup(), line[3] === 1);
    let log = solver.log();
    if (line[3]) {
        const { real, imaginary, rankDeficient, residual } = solver.solve(...b);
        log += solver.log();
        const x = range(n).flatMap(i => [real[i], imaginary[i]]), y = new Array(2 * n).fill(0);
        if (c === 0) close(x, line.slice(5, 15), "x");
        assert.equal(rankDeficient, c > 0);
        for (const [i, j, p, q] of entries) {
            y[2 * i] += p * real[j] - q * imaginary[j];
            y[2 * i + 1] += p * imaginary[j] + q * real[j];
        }
        close(y, line.slice(15), "A x");
        assert.ok(c > 0 || residual < 1e-14);
        assert.throws(() => solver.solve(b[0], b[1].slice(1)));
    } else assert.equal(solver.errorMessage(), "LU factorization reported a problem, zero diagonal for instance");
    assert.equal(stable(log), text[`complex ${kind} ${c}`]);
}
// The singular QR at its largest accepted size, 1024 unknowns, and one above, as in solver_direct_ls.rs.
for (const n of [1024, 1025]) {
    const solver = (await problem(0)).createDirectSolver({ type: "SPARSE_QR" });
    const entries = [[0, 0, 1], [0, 1, 1], [1, 0, 1], [1, 1, 1], ...range(n - 2).map(i => [i + 2, i + 2, 1])];
    solver.setMatrix(n, entries);
    const rhs = range(n).map(i => (i < 2 ? 2 : i));
    solver.setRhs(rhs);
    if (n === 1024) {
        const start = performance.now();
        assert.ok(solver.setupCurrent().ok);
        solver.solveCurrent();
        const x = solver.solution();
        assert.ok(solver.rankDeficient() && Math.abs(x[0] - 1) < 1e-12 && Math.abs(x[1] - 1) < 1e-12);
        assert.ok(rhs.slice(2).every((b, i) => Math.abs(x[i + 2] - b) < 1e-12));
        console.log(`singular QR of 1024 unknowns: ${((performance.now() - start) / 1000).toFixed(1)} s`);
    } else {
        assert.equal(solver.setupCurrent().ok, false);
        const before = Array.from(solver.solution());
        assert.throws(() => solver.solveCurrent());
        assert.deepEqual(Array.from(solver.solution()), before);
        assert.equal(solver.solveCalls(), 0);
    }
}
console.log(`solver_direct_ls.mjs: ${samples} values, largest relative error ${worst}`);
