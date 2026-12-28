import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { reduceCms } from "../web/chrono.mjs";

// Same file and declared tolerances as modal_cms.rs: 1e-8 relative to the largest entry of each
// Chrono quantity, 1e-14 for the frequencies, and the residual of the frame below Chrono's
// threshold 1e-8 |M_red| for both.
// The instances of reduceCms, to read the size of their memory.
const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("modal-cms.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 40);

function reader(line) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    const mat = () => {
        const r = next(), c = next();
        at += r * c;
        return { rows: r, cols: c, data: v.slice(at - r * c, at) };
    };
    return { next, mat, vec: () => mat().data, done: () => assert.equal(at, v.length) };
}

let worst = 0, worstName = "";
function compare(what, a, b, tol) {
    assert.equal(a.length, b.length, what);
    const scale = b.reduce((s, x) => Math.max(s, Math.abs(x)), 0);
    let diff = 0;
    for (let i = 0; i < a.length; ++i) diff = Math.max(diff, Math.abs(a[i] - b[i]));
    const e = scale > 0 ? diff / scale : diff;
    if (e / tol > worst) [worst, worstName] = [e / tol, what];
    assert.ok(e <= tol, `${what}: relative error ${e} above ${tol}`);
}
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const compareMatrix = (what, a, b, tol) => {
    assert.deepEqual([a.rows, a.cols], [b.rows, b.cols], what);
    compare(what, a.data, b.data, tol);
};

const tol = 1e-8;
let rayleigh = false;
for (let first = 0; first < lines.length; first += 4) {
    const r = reader(lines[first]);
    const id = r.next(), kind = r.next(), herting = r.next() === 1, numModes = r.next();
    const dampingKind = r.next(), alpha = r.next(), beta = r.next(), correction = r.next() === 1;
    const factors = r.vec(), gravity = r.vec();
    const [nb, ni, ncb, nci] = [r.next(), r.next(), r.next(), r.next()];
    const [m, k, rr, cq, custom, reduced] = [r.mat(), r.mat(), r.mat(), r.mat(), r.mat(), r.mat()];
    const framePosition = r.vec(), frameRotation = r.vec(), positions = r.vec();
    const eigenvalues = r.vec(), vectors = r.mat();
    const columns = Array.from({ length: numModes },
        (_, j) => Array.from({ length: vectors.rows }, (_, i) => vectors.data[i * vectors.cols + j]));
    const damping = [
        { kind: "none" }, { kind: "rayleigh", alpha, beta }, { kind: "factor-rmm", factors },
        { kind: "factor-rayleigh", factors, alpha, beta }, { kind: "reduction-r", matrix: rr.data },
        { kind: "reduction-r", matrix: custom.data }, { kind: "custom", matrix: reduced.data },
    ][dampingKind];
    const states = [1, 2, 3].map(s => {
        const q = reader(lines[first + s]);
        assert.equal(q.next(), id);
        const state = q.next();
        const x = q.vec(), v = q.vec();
        const expected = {
            position: q.vec(), rotation: q.vec(), velocity: q.vec(), angularVelocity: q.vec(),
            residual: q.vec(), u: q.vec(), e: q.vec(), edt: q.vec(), quadratic: q.vec(), forces: q.vec(),
        };
        const loads = q.vec();
        Object.assign(expected, {
            internalForces: q.vec(), psi: q.mat(), mass: q.mat(), stiffness: q.mat(),
            modal: [q.mat(), q.mat(), q.mat()], fullPositions: q.vec(), internalSpeeds: q.vec(),
        });
        q.done();
        return { state, x, v, loads, expected };
    });
    const fullModel = {
        boundaryItems: nb, internalItems: ni, boundaryConstraints: ncb, internalConstraints: nci,
        mass: m.data, stiffness: k.data, jacobian: cq.data, positions, framePosition, frameRotation,
    };
    const settings = {
        reduction: herting ? "herting" : "craig-bampton", staticCorrection: correction,
        internalNodesUpdate: correction || kind === 1, damping, compiledQuirks: true,
        modes: { eigenvalues, vectors: columns }, gravity, states,
    };
    const result = await reduceCms(module, fullModel, { ...settings, automaticGravity: kind === 1 });
    if (kind === 1) {
        // SetModalAutomaticGravity is on by default (ChCmsAssembly.h:734): an omitted option gives the gravity run,
        // and switching it off changes the forces of the reduced state.
        assert.ok(norm(gravity) > 0);
        const forces = r => r.states.map(s => Array.from(s.forces));
        assert.deepEqual(forces(await reduceCms(module, fullModel, settings)), forces(result));
        assert.notDeepEqual(forces(await reduceCms(module, fullModel, { ...settings, automaticGravity: false })),
            forces(result));
    }
    if (id === 5) {
        // Compare the changing projection to a separate run with each state's reduced matrix
        // supplied explicitly. Only the velocity rows of the constrained beam dissipate power.
        const options = { ...settings, compiledQuirks: false };
        const projected = await reduceCms(module, fullModel, {
            ...options, damping: { kind: "reduction-r", matrix: custom.data },
        });
        const n = 6 * (nb + ni);
        for (const [i, { psi, modal }] of projected.states.entries()) {
            const k = psi.cols;
            const matrix = new Float64Array(k * k);
            for (let row = 0; row < n; ++row)
                for (let col = 0; col < n; ++col) {
                    const r = custom.data[row * n + col];
                    if (!r) continue;
                    for (let j = 0; j < k; ++j)
                        for (let l = 0; l < k; ++l)
                            matrix[j * k + l] += psi.data[row * k + j] * r * psi.data[col * k + l];
                }
            assert.notDeepEqual(matrix, projected.damping.data);
            const explicit = await reduceCms(module, fullModel, {
                ...options, damping: { kind: "custom", matrix }, states: states.slice(0, i + 1),
            });
            compareMatrix("updated static damping", modal.damping, explicit.states[i].modal.damping, tol);
        }
    }
    const tag = s => `model ${id} ${s}`;
    const frequencies = r.vec();
    compare(tag("frequencies"), result.frequencies, frequencies, 1e-14);
    // DoModalReduction with the Krylov-Schur solver, as reduction_with_the_rust_eigenvalue_solver: the same
    // frequencies, to the solver tolerance.
    const krylov = await reduceCms(module, fullModel, { ...settings, modes: undefined, numModes, states: [] });
    compare(tag("Krylov-Schur frequencies"), krylov.frequencies, frequencies, 1e-8);
    for (const tolerance of [0, 1, NaN])
        await assert.rejects(reduceCms(module, fullModel, { ...settings, modes: undefined, numModes, tolerance, states: [] }), RangeError);
    // GetTimeMatrixAssembly, GetTimeModalSolver and GetTimeSetup: with a clock that goes on by 1 s, one interval each
    // but for the two that Chrono never starts. Given modes read no clock; ResetTimers gives zero.
    let seconds = 0;
    const timed = await reduceCms(module, fullModel,
        { ...settings, modes: undefined, numModes, states: [], clock: () => 1000 * ++seconds });
    assert.deepEqual(timed.times, { matrixAssembly: 0, modalSolver: 1, setup: 0, afterReset: 0 });
    assert.equal(seconds, 6);
    const documented = await reduceCms(module, fullModel,
        { ...settings, compiledQuirks: false, modes: undefined, numModes, states: [], clock: () => 1000 * ++seconds });
    assert.deepEqual(documented.times, { matrixAssembly: 1, modalSolver: 1, setup: 1, afterReset: 0 });
    assert.deepEqual(result.times, { matrixAssembly: 0, modalSolver: 0, setup: 0, afterReset: 0 });
    assert.equal(result.constraintScale, r.next());
    for (const [name, value] of [["Psi", result.psi], ["M_red", result.mass], ["K_red", result.stiffness],
        ["R_red", result.damping], ["Q_0", result.q0], ["P_perp", result.pPerp],
        ...result.inertiaInvariants.map((n, i) => [`N_${i}`, n]), ["C_red", result.cRed],
        ["modal M", result.modal.mass], ["modal K", result.modal.stiffness], ["modal R", result.modal.damping]]) {
        compareMatrix(tag(name), value, r.mat(), tol);
    }
    r.done();
    // GetEigenValues and GetEigenVectors: the modal analysis printed before Chrono clears it; the
    // damping ratios that Chrono never computes (empty with compiledQuirks).
    assert.deepEqual(Array.from(result.eigenvalues), eigenvalues);
    result.eigenvectors.forEach((v, j) => assert.deepEqual(Array.from(v), columns[j]));
    assert.equal(result.usingStaticCorrection, correction);
    assert.equal(result.automaticGravity, kind === 1);
    assert.deepEqual(Array.from(result.initialState), positions);
    assert.deepEqual(result.dampingRatios, []);
    if (dampingKind === 1 && !herting) {
        // Rayleigh damping of Craig-Bampton modes: alpha / (2 w) + beta w / 2; SetFullStateReset after the states.
        const own = await reduceCms(module, fullModel, { ...settings, compiledQuirks: false, reset: true });
        assert.equal(own.dampingRatios.length, numModes);
        own.dampingRatios.forEach((z, j) => {
            const w = 2 * Math.PI * own.frequencies[j];
            const expected = alpha / (2 * w) + beta * w / 2;
            assert.ok(Math.abs(z - expected) <= 1e-10 * expected, `${z} ${expected}`);
        });
        assert.deepEqual(Array.from(own.reset.x), [...positions.slice(0, 7 * nb), ...Array(numModes + (correction ? 1 : 0)).fill(0)]);
        assert.ok(own.reset.v.every(v => v === 0));
        assert.deepEqual(Array.from(own.reset.fullPositions), positions);
        const kept = await reduceCms(module, fullModel, { ...settings, reset: true });
        assert.deepEqual(Array.from(kept.reset.x), states.at(-1).x);
        rayleigh = true;
    }
    states.forEach(({ state, expected: x }, i) => {
        const s = result.states[i];
        const t = what => `model ${id} state ${state} ${what}`;
        compare(t("F position"), s.frame.position, x.position, tol);
        compare(t("F rotation"), s.frame.rotation, x.rotation, tol);
        compare(t("F velocity"), s.frame.velocity, x.velocity, tol);
        compare(t("F angular velocity"), s.frame.angularVelocity, x.angularVelocity, tol);
        const threshold = 1e-8 * norm(result.states[i].mass.data);
        assert.ok(norm(s.residual) < threshold && norm(x.residual) < threshold, t("residual"));
        compare(t("u"), s.displacement, x.u, tol);
        compare(t("e"), s.elastic, x.e, tol);
        compare(t("edt"), s.elasticVelocity, x.edt, tol);
        compare(t("quadratic terms"), s.quadraticTerms, x.quadratic, tol);
        compare(t("forces"), s.forces, x.forces, tol);
        compare(t("internal forces"), s.internalForces, x.internalForces, tol);
        compareMatrix(t("Psi"), s.psi, x.psi, tol);
        compareMatrix(t("M_red"), s.mass, x.mass, tol);
        compareMatrix(t("K_red"), s.stiffness, x.stiffness, tol);
        compareMatrix(t("modal M"), s.modal.mass, x.modal[0], tol);
        compareMatrix(t("modal K"), s.modal.stiffness, x.modal[1], tol);
        compareMatrix(t("modal R"), s.modal.damping, x.modal[2], tol);
        compare(t("full positions"), s.fullPositions, x.fullPositions, tol);
        compare(t("internal speeds"), s.fullVelocities.subarray(6 * nb), x.internalSpeeds, tol);
    });
}
// Invalid inputs are rejected: a Herting basis with five modes, a mode of the wrong length and a
// state of the wrong length.
{
    const r = reader(lines[4]);
    const values = [r.next(), r.next(), r.next(), r.next(), r.next(), r.next(), r.next(), r.next()];
    assert.equal(values[2], 1);
    r.vec(); r.vec();
    const [nb, ni] = [r.next(), r.next(), r.next(), r.next()];
    const [m, k] = [r.mat(), r.mat()];
    r.mat(); r.mat(); r.mat(); r.mat();
    const framePosition = r.vec(), frameRotation = r.vec(), positions = r.vec();
    const eigenvalues = r.vec(), vectors = r.mat();
    const columns = Array.from({ length: eigenvalues.length },
        (_, j) => Array.from({ length: vectors.rows }, (_, i) => vectors.data[i * vectors.cols + j]));
    const model = { boundaryItems: nb, internalItems: ni, mass: m.data, stiffness: k.data, positions, framePosition, frameRotation };
    const run = (modes, states = []) => reduceCms(module, model, { reduction: "herting", modes, states });
    await run({ eigenvalues, vectors: columns });
    await assert.rejects(run({ eigenvalues: eigenvalues.slice(0, 5), vectors: columns.slice(0, 5) }));
    await assert.rejects(run({ eigenvalues, vectors: columns.map((c, j) => j ? c : c.slice(1)) }));
    await assert.rejects(run({ eigenvalues, vectors: columns }, [{ x: [1], v: [0] }]));
}
assert.ok(rayleigh);
// Bounded work: at most 120 items, 720 constraints, 100 modes and an output of 2^20 values. The
// largest accepted models, 120 items with 720 constraints and either 100 modes with 3 states or
// 4 modes with 58 states (the most of 2^20 values), stay below 96 MiB of Wasm memory in each call.
{
    const model = (nb, ni, ncb, nci) => {
        const n = 6 * (nb + ni);
        const mass = new Float64Array(n * n), stiffness = new Float64Array(n * n);
        for (let i = 0; i < n; ++i) {
            mass[i * n + i] = 1;
            stiffness[i * n + i] = 2;
            if (i + 1 < n) stiffness[i * n + i + 1] = stiffness[(i + 1) * n + i] = -0.5;
        }
        // Boundary constraints on the boundary coordinates, internal ones on distinct internal ones.
        const jacobian = new Float64Array((ncb + nci) * n);
        for (let r = 0; r < ncb; ++r) jacobian[r * n + (r % (6 * nb))] = 1;
        for (let r = 0; r < nci; ++r) jacobian[(ncb + r) * n + 6 * nb + r] = 1;
        const positions = Array.from({ length: nb + ni }, (_, i) => [i, 0, 0, 1, 0, 0, 0]).flat();
        return { boundaryItems: nb, internalItems: ni, boundaryConstraints: ncb, internalConstraints: nci,
            mass, stiffness, jacobian, positions, framePosition: [0, 0, 0], frameRotation: [1, 0, 0, 0] };
    };
    const options = (ni, count, states) => {
        const rows = 6 * ni;
        const modes = { eigenvalues: Array.from({ length: count }, (_, j) => -1 - j), vectors: Array.from(
            { length: count }, (_, j) => Float64Array.from({ length: rows }, (_, i) => Math.sin((i + 1) * (j + 1)))) };
        return { modes, states: Array.from({ length: states }, (_, s) => ({ x: [s, 0, 0, 1, 0, 0, 0,
            ...Array(count).fill(0)], v: Array(6 + count).fill(0.01 * s) })) };
    };
    await assert.rejects(reduceCms(module, model(1, 120, 0, 0), options(120, 4, 1)), RangeError);
    await assert.rejects(reduceCms(module, model(1, 119, 121, 600), options(119, 4, 1)), RangeError);
    await assert.rejects(reduceCms(module, model(1, 119, 120, 600), options(119, 101, 1)), RangeError);
    await assert.rejects(reduceCms(module, model(1, 119, 120, 600), options(119, 4, 59)), RangeError);
    await assert.rejects(reduceCms(module, model(1, 119, 120, 600), options(119, 100, 4)), RangeError);
    for (const [count, states] of [[100, 3], [4, 58], [100, 3]]) {
        const result = await reduceCms(module, model(1, 119, 120, 600), options(119, count, states));
        assert.equal(result.states.length, states);
        const bytes = instances.at(-1).memory.buffer.byteLength;
        assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
        console.log(`largest model, ${count} modes, ${states} states: ${(bytes / 2 ** 20).toFixed(1)} MiB`);
    }
    // The largest model with 100 modes of the Krylov-Schur solver, and 101 modes rejected.
    const { states: _, modes: __, ...rest } = options(119, 100, 0);
    await assert.rejects(reduceCms(module, model(1, 119, 120, 600), { ...rest, numModes: 101 }), RangeError);
    const krylov = await reduceCms(module, model(1, 119, 120, 600), { ...rest, numModes: 100, states: [] });
    assert.equal(krylov.eigenvalues.length, 100);
    const bytes = instances.at(-1).memory.buffer.byteLength;
    assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
    console.log(`largest model, 100 Krylov-Schur modes: ${(bytes / 2 ** 20).toFixed(1)} MiB`);
}
console.log(`modal-cms: 10 reductions, 30 states; worst fraction of the tolerance ${worst.toExponential(3)} (${worstName})`);
