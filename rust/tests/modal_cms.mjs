import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { reduceCms } from "../web/chrono.mjs";

// Same file and declared tolerances as modal_cms.rs: 1e-8 relative to the largest entry of each
// Chrono quantity, 1e-14 for the frequencies, and the residual of the frame below Chrono's
// threshold 1e-8 |M_red| for both.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("modal-cms.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(lines.length, 28);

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
    const result = await reduceCms(module, {
        boundaryItems: nb, internalItems: ni, boundaryConstraints: ncb, internalConstraints: nci,
        mass: m.data, stiffness: k.data, damping: rr.data, jacobian: cq.data, positions, framePosition, frameRotation,
    }, {
        reduction: herting ? "herting" : "craig-bampton", staticCorrection: correction,
        internalNodesUpdate: correction || kind === 1, automaticGravity: kind === 1, damping, compiledQuirks: true,
        modes: { eigenvalues, vectors: columns }, gravity, states,
    });
    const tag = s => `model ${id} ${s}`;
    compare(tag("frequencies"), result.frequencies, r.vec(), 1e-14);
    assert.equal(result.constraintScale, r.next());
    for (const [name, value] of [["Psi", result.psi], ["M_red", result.mass], ["K_red", result.stiffness],
        ["R_red", result.damping], ["Q_0", result.q0], ["P_perp", result.pPerp],
        ...result.inertiaInvariants.map((n, i) => [`N_${i}`, n]), ["C_red", result.cRed],
        ["modal M", result.modal.mass], ["modal K", result.modal.stiffness], ["modal R", result.modal.damping]]) {
        compareMatrix(tag(name), value, r.mat(), tol);
    }
    r.done();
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
console.log(`modal-cms: 7 reductions, 21 states; worst fraction of the tolerance ${worst.toExponential(3)} (${worstName})`);
