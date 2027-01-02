// Run from the repository root after building the Wasm module. Replays sph-run.csv and sph-fea-run.csv (steps of the explicit SPH solver
// composed of the real Chrono::FSI kernels, src/tests/rust/sph-run.sh) through createSphRun with the tolerance of the
// native replay sph_run.rs: counts exact, states, rates and loads within 1e-11 max(1, |reference|) (see sph_run.rs).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSphRun, createSphRunFromYaml } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
// One comparison per case, so that each case reports its own largest error.
let current = replay(1e-11), overall = 0;
const close = (...args) => current.close(...args);
const largest = () => Math.max(overall, current.largest());
const close3 = (a, e, what) => a.forEach((x, k) => close(x, e[k], what));
const table = async name => parse(await readFile(new URL(name, import.meta.url), "utf8"));
const all = [...await table("sph-run.csv"), ...await table("sph-fea-run.csv")];
// Cartesian walls on every side but Z_POS (bit 4).
const SIDES = 0xFFFF & ~(1 << 4);
// ChFsiProblemCartesian::Construct side flag Z_NEG (BoxSide.Z_NEG).
const Z_NEG = 1 << 5;

// The body state of row 15 (after the leading fields).
// The prescribed motion of the wheel of sph-run.sh (rows 15): constant linear and angular accelerations, the orientation
// QuatFromAngleX(-pi/2) * QuatFromAngleZ(w0.z t + alpha.z t^2 / 2).
function wheelMotion(p0, step, dt) {
    const t = step * dt, v0 = [0.3, 0, -0.05], a = [2, 0.5, -1], w0 = [0.5, -0.2, 5], alpha = [1, 2, 30];
    const p = p0.map((x, k) => x + v0[k] * t + a[k] * (0.5 * t * t));
    const half = (w0[2] * t + 0.5 * alpha[2] * t * t) / 2, [c, s] = [Math.cos(half), Math.sin(half)];
    const [cx, sx] = [Math.cos(-Math.PI / 4), Math.sin(-Math.PI / 4)];
    const q = [cx * c, sx * c, -sx * s, cx * s];
    return [...p, ...q, ...v0.map((x, k) => x + a[k] * t), ...a, ...w0.map((x, k) => x + alpha[k] * t), ...alpha];
}

const bodyState = b => ({ pos: b.slice(0, 3), rot: b.slice(3, 7), velocity: b.slice(7, 10), acceleration: b.slice(10, 13),
    angularVelocity: b.slice(13, 16), angularAcceleration: b.slice(16, 19) });

// The settings of sph-run.sh for case row `r` (tag 1), with the body shape of row 16 and the first body state of rows 15
// (a held body at the position of row 1 without them).
// With `patch`, the block is the moving patch of case 6 (buffer 0.07 m, shift 0.02 m, the compiled index update).
function options(r, shape, first, patch = false) {
    const crm = r[2] === 1;
    return {
        problem: crm ? "crm" : "cfd", kernel: "cubic", spacing: r[5], h: r[6], density: r[16], viscosity: r[17], soundSpeed: r[15],
        viscosityMethod: crm ? "artificialBilateral" : "artificialUnilateral", artificialViscosity: crm ? 0.5 : 0.03,
        densityDelta: crm ? null : 0.1, epsMinDistance: 0.01, gravity: [0, 0, crm ? -9.81 : -9.8], freeSurfaceThreshold: 2.4,
        shifting: crm ? null : { method: "xsph", xsph: 0.5 },
        granular: { rheology: r[3] === 1 ? "mcc" : "muOfI", muS: 0.7, mu2: 0.7, mccVLambda: 1.8 },
        // Case 28 takes the consistent gradient and Laplacian.
        consistentGradient: r[1] === 28, consistentLaplacian: r[1] === 28,
        integrator: ["euler", "rk2", "symplectic", "implicit"][r[4]], layers: r[7], zeroHeight: r[18],
        // Case 14 is a block without walls periodic along x, y and z, case 15 a tank with a floor only periodic along x
        // and y, both in the domain of the case row; they re-initialize the density after 5 evaluations and at once.
        // Case 16 is the tank of case 15 with the lateral flow (12, -11, 0) m/s across the periodic x and y sides.
        box: { size: r.slice(19, 22), sides: r[1] === 14 ? 0 : r[1] === 15 || r[1] === 16 ? Z_NEG : SIDES },
        domain: r[1] >= 14 && r[1] <= 16 ? { min: r.slice(26, 29), max: r.slice(29, 32), periodic: [true, true, r[1] === 14] } : null,
        densityReinitSteps: r[1] === 14 ? 5 : r[1] === 15 || r[1] === 16 ? 0 : 2147483647,
        velocity: r[1] === 16 ? [12, -11, 0] : [0, 0, 0],
        // The implicit cases (row 18): case 10 stops the pressure iteration at 1e-5 Pa s, case 11 after 2 iterations with
        // the compiled self term of the shifting; 9 and 10 take the default without it.
        implicit: { absTol: r[1] === 10 || r[1] === 30 ? 1e-5 : 0, maxIter: r[1] === 11 ? 2 : 1000,
            beta: r[1] === 19 ? 0.5 : r[1] === 25 ? 0 : 1, densityProjection: r[1] === 19 },
        // Case 12 searches at every fifth step.
        proximitySearchSteps: r[1] === 12 || r[1] >= 29 ? 5 : 1,
        // Cases 20 to 23 take the Holmes boundary.
        boundaryMethod: r[1] >= 20 && r[1] < 24 ? "holmes" : "adami",
        compiledQuirks: r[4] !== 3 || r[1] === 11 || r[1] === 25,
        patch: patch ? { buffer: 0.07, shift: 0.02, compiledQuirks: true } : null,
        bodies: shape ? [{ ...(first ? bodyState(first.slice(3)) : { pos: r.slice(22, 25) }),
            shapes: [{ kind: shape[2] === 1 ? "cylinder" : "sphere", center: shape.slice(3, 6), radius: shape[6], length: shape[7] }] }] : [],
    };
}

// The FEA meshes of cases 24 to 27 (rows 21, 22 and 24 of sph-run.sh): the surfaces, and their node states at step `step`
// (constant accelerations from the first rows 24), per dimension.
function feaMeshes(mine, dt) {
    const heads = [1, 2].map(d => mine.filter(r => r[0] === 21 && r[2] === d));
    const first = [1, 2].map(d => mine.filter(r => r[0] === 24 && r[2] === 0 && r[3] === d));
    const starts = heads.map(l => l.map((_, i) => l.slice(0, i).reduce((n, h) => n + h[4], 0)));
    const nodes = (d, i) => first[d].slice(starts[d][i], starts[d][i] + heads[d][i][4]);
    const on = v => v.map(x => x !== 0);
    const surfaces = heads.flatMap((l, d) => l.map((h, i) => {
        const elements = mine.filter(r => r[0] === 22 && r[2] === d + 1 && r[3] === h[3]);
        return { nodes: nodes(d, i).map(r => r.slice(5, 8)), average: h[9] === 1, removeCenter: h[8] !== 0, ...(d === 0
            ? { pattern: ["FULL", "STAR"][h[7]], segments: elements.map(e => ({ nodes: e.slice(5, 7), owns: on(e.slice(7, 9)) })) }
            : { pattern: ["CENTERED", "OUTWARD"][h[7]], triangles: elements.map(e => ({ nodes: e.slice(5, 8), ownsNode: on(e.slice(8, 11)),
                ownsEdge: on(e.slice(11, 14)) })) }) };
    }));
    const states = step => {
        const t = step * dt;
        const [meshes1D, meshes2D] = heads.map((l, d) => l.map((h, i) => {
            const rows = nodes(d, i), s = {
                pos: rows.map(r => [0, 1, 2].map(k => r[5 + k] + r[8 + k] * t + r[11 + k] * (0.5 * t * t))),
                vel: rows.map(r => [0, 1, 2].map(k => r[8 + k] + r[11 + k] * t)), acc: rows.map(r => r.slice(11, 14)) };
            return h[9] === 2 ? { ...s, dir: rows.map(r => r.slice(14, 17)) } : s;
        }));
        return { meshes1D, meshes2D };
    };
    return { heads, surfaces, states };
}

// The plate, the node directions and the active boxes, then rows 21 to 24, 27 and 28. Returns their number.
function startMeshes(run, mine, id, { heads, states }) {
    const at = tag => mine.filter(r => r[0] === tag), plate = at(27), [frame] = at(28);
    if (frame) {
        const { fluid, wall, markers } = run.state();
        run.addFsiBoundary(plate.map(r => r.slice(2, 5)), { pos: frame.slice(2, 5), rot: frame.slice(5, 9) });
        assert.equal(run.markers, markers.length + plate.length);
        const now = run.state();
        assert.equal(now.wall, wall + plate.length);
        plate.forEach((r, i) => close3(now.markers[fluid + wall + i].position, r.slice(5, 8), `case ${id} boundary point ${i}`));
    }
    run.setMeshStates(states(0));
    run.useNodeDirections(["none", "average", "exact"][heads[0][0][9]]);
    heads[0].forEach((h, i) => h[10] && run.setActiveDomainMesh1D(i, { min: h.slice(11, 14), max: h.slice(14, 17) }));
    heads[1].forEach((h, i) => h[10] && run.setActiveDomainMesh2D(i, { min: h.slice(11, 14), max: h.slice(14, 17) }));
    if (id === 27) run.setActiveDomain([0.1, 0.1, 0.1]);
    const { markers } = run.state(), rows = at(23), first = markers.length - rows.length, cables = rows.filter(r => r[2] === 1).length;
    for (const r of rows) {
        const m = markers[first + (r[2] === 1 ? 0 : cables) + r[3]], what = `case ${id} mesh marker ${r[2]} ${r[3]}`;
        assert.equal(m.code, r[2] + 1, what);
        close3(m.position, r.slice(8, 11), what);
    }
    for (const r of at(24)) {
        const s = Object.values(states(r[2]))[r[3] - 1], what = `case ${id} step ${r[2]} node ${r[4]}`;
        ["pos", "vel", "acc"].forEach((k, j) => close3(s.flatMap(m => m[k])[r[4]], r.slice(5 + 3 * j, 8 + 3 * j), what));
    }
    return [21, 22, 23, 24, 27, 28].reduce((n, tag) => n + at(tag).length, 0);
}

// The least change of the pressure that the density resolves: c^2 times the spacing of the numbers at 1000 kg/m^3, 2^-43 (45.38
// m/s: 2.3e-10 Pa). The powers of the equation of state differ by that much between the libm of Wasm and of the reference;
// near the free surface it exceeds 1e-11 of the pressure. Zero but for the fluid cases with FEA meshes.
let pressureStep = 0;

function state(crm, m, v, what) {
    close3(m.position, v.slice(0, 3), what);
    close3(m.velocity, v.slice(3, 6), what);
    close(m.rho, v[6], what);
    close(m.pressure, v[7], what, pressureStep);
    if (crm) {
        close3(m.tauDiag, v.slice(8, 11), what);
        close3(m.tauOff, v.slice(11, 14), what);
        close3(m.mcc, v.slice(14, 17), what);
    }
}

// The tank of case 18 read from the fluid files of sphere_drop, with the spacing and size of the case row and
// use_variable_time_step: true.
async function yamlTank(r) {
    const read = name => readFile(new URL(`../../data/yaml/fsi/sphere_drop/${name}`, import.meta.url), "utf8");
    const swap = (text, from, to) => (assert.equal(text.split(from).length, 2, from), text.replace(from, to));
    let solver = swap(await read("sph_solver.yaml"), "initial_spacing: 0.025", `initial_spacing: ${r[5]}`);
    solver = swap(solver, "use_variable_time_step: false", "use_variable_time_step: true");
    let model = swap(await read("sph_model.yaml"), "\n    dimensions: [0.8, 0.8, 1.2]", `\n    dimensions: [${r.slice(19, 22)}]`);
    model = swap(model, "zero_height: 1.2", `zero_height: ${r[18]}`);
    return createSphRunFromYaml(module, "sph.yaml", await read("sph.yaml"), { "sph_model.yaml": model, "sph_solver.yaml": solver });
}

async function replayCase(id) {
    overall = largest();
    current = replay(1e-11);
    const mine = all.filter(r => r[1] === id);
    const head = mine.find(r => r[0] === 1);
    const crm = head[2] === 1;
    pressureStep = id >= 24 && id < 28 && !crm ? head[15] ** 2 * 2 ** -43 : 0;
    const motion = mine.filter(r => r[0] === 15);
    const moves = mine.filter(r => r[0] === 17);
    const fea = (id >= 24 && id < 28) || id === 31 ? feaMeshes(mine, head[9]) : null;
    const run = id === 18 ? await yamlTank(head) : await createSphRun(module, { ...options(head, mine.find(r => r[0] === 16), motion[0], moves.length > 0),
        meshes: fea?.surfaces ?? [] });
    let checked = 1;
    if (fea) checked += startMeshes(run, mine, id, fea);
    // Case 17: the active box of SetActiveDomain(0.2, 0.2, 0.2) around its held sphere and a free-flow duration of 2e-4 s.
    if (id === 17) {
        run.setActiveDomain([0.2, 0.2, 0.2]);
        run.setFreeFlowDuration(2e-4);
    }
    if (id === 29) {
        run.setActiveDomain([0.12, 0.12, 0.12]);
        run.setFreeFlowDuration(2e-4);
    }
    if (id === 30) run.setActiveDomain([0.38, 0.38, 0.38]);
    const s0 = run.state();
    assert.deepEqual([s0.fluid, s0.wall, s0.markers.length - s0.fluid - s0.wall - mine.filter(r => r[0] === 23).length], head.slice(11, 14), `case ${id} counts`);
    assert.equal(run.markers, s0.markers.length);
    close(s0.markerMass, head[14], `case ${id} marker mass`);
    close3(s0.domain.min, head.slice(26, 29), `case ${id} domain`);
    close3(s0.domain.max, head.slice(29, 32), `case ${id} domain`);
    // The settings of the case row, the body shape and the prescribed motion, as in sph_run.rs.
    close(head[6], (crm ? 1.2 : 1) * head[5], "h");
    assert.equal(head[8], 1);
    close(head[15], crm ? 22.140372138502382 : 45.38, "sound speed");
    assert.deepEqual(head.slice(16, 18), crm ? [1700, 1e-3] : [1000, 1]);
    assert.ok(Number.isInteger(head[10]));
    // Row 18 of an implicit case: the settings of options() and num_neighbors (27 lattice points within 2 h = 2 d0).
    for (const r of mine.filter(r => r[0] === 18)) {
        const o = options(head);
        assert.deepEqual(r.slice(2), [o.implicit.absTol, o.implicit.maxIter, o.implicit.beta, 0.5, Number(o.compiledQuirks), 27], `case ${id} settings`);
        checked++;
    }
    const shape = mine.find(r => r[0] === 16);
    if (shape) {
        const wheel = shape[2] === 1;
        assert.equal(wheel, motion.length > 0 && id !== 17);
        close(shape[6], head[25], "shape radius");
        close(shape[7], wheel ? 0.04 : 0, "shape length");
        close3(shape.slice(3, 6), wheel ? [0.004, -0.003, 0.002] : [-0.03, 0.02, -0.01], "shape center");
        checked++;
    }
    for (const b of motion) {
        // The held, turned sphere of case 17 keeps the body position of the case row.
        if (id === 17) {
            close3(b.slice(3, 6), head.slice(22, 25), `case ${id} held body`);
            assert.ok(b.slice(10).every(v => v === 0), `case ${id} held body`);
        } else close3(b.slice(3), wheelMotion(head.slice(22, 25), b[2], head[9]), `case ${id} step ${b[2]} motion`);
        checked++;
    }
    for (const r of mine.filter(r => r[0] === 2)) {
        const m = s0.markers[r[2]], what = `case ${id} initial marker ${r[2]}`;
        assert.equal(m.code, r[3], what);
        close3(m.position, r.slice(4, 7), what);
        close3(m.velocity, r.slice(7, 10), what);
        close(m.rho, r[10], what);
        close(m.pressure, r[11], what);
        close(m.viscosity, r[12], what);
        if (crm) {
            close3(m.tauDiag, r.slice(13, 16), what);
            close3(m.tauOff, r.slice(16, 19), what);
            close3(m.mcc, r.slice(19, 22), what);
        }
        checked++;
    }
    const [dt, steps] = [head[9], head[10]];
    for (let step = 0; step < steps; step++) {
        const b = motion.find(r => r[2] === step);
        if (step > 0 && b) run.setBody(0, bodyState(b.slice(3)));
        if (step > 0 && fea) run.setMeshStates(fea.states(step));
        // GetAccelerations of the markers on solids, the last ones of every group.
        const solids = mine.filter(r => r[0] === 29 && r[2] === step), all = solids.length ? run.group("ALL").accelerations : [];
        for (const r of solids) {
            close3(all[r[3]], r.slice(4, 7), `case ${id} step ${step} acceleration ${r[3]}`);
            checked++;
        }
        if (moves.length > 0) {
            const m = moves.find(m => m[2] === step);
            assert.equal(run.synchronize(b[3]), m !== undefined, `case ${id} step ${step} patch move`);
            if (m) {
                const { domain } = run.state();
                close3(domain.min, m.slice(18, 21), `case ${id} step ${step} patch domain`);
                close3(domain.max, m.slice(21, 24), `case ${id} step ${step} patch domain`);
                checked++;
            }
        }
        // GetCurrentStepSize of case 18, as the file sets it: the fixed step first, then computeTimeStep.
        run.step(id === 18 ? Math.max(run.timeStep().current ?? dt, 1e-6) : dt, { record: true });
        if (id === 17 && step === steps - 1) {
            const { active, extended } = run.activeCounts();
            assert.ok(0 < active && active < extended && extended < run.markers, `${active} ${extended}`);
        }
        const at = tag => mine.filter(r => r[0] === tag && r[2] === step);
        for (const r of at(32)) {
            assert.deepEqual(run.activeCounts(), { active: r[3], extended: r[4] });
            checked++;
        }
        const rows10 = at(10), rows11 = at(11), rows12 = at(12), rows13 = at(13), rows14 = at(14);
        // Rows 20 (cases 0, 3, 4 and 18): computeTimeStep after the step, the next step size with the variable time step.
        for (const r of at(20)) {
            const t = id === 18 ? run.timeStep() : run.timeStep(true), what = `case ${id} step ${step} time step`;
            close(t.courant, r[3], what);
            close(t.acceleration, r[4], what);
            close(t.current, r[5], what);
            checked++;
        }
        // The Jacobi solves: iteration counts exactly, the last change to 1e-6 of itself (a difference of near iterates) plus
        // the rounding of the iterates (half an ulp of the largest speed).
        const speed = at(19).length ? Math.max(1, ...run.state().markers.flatMap(m => m.velocity.map(Math.abs))) : 1;
        for (const r of at(19)) {
            const { velocity: v, pressure: p } = run.record("solves"), what = `case ${id} step ${step} solves`;
            assert.deepEqual([v.iterations, p.iterations], [r[3], r[5]], what);
            for (const [x, e] of [[v.residual, r[4]], [p.residual, r[6]]]) assert.ok(Math.abs(x - e) <= 1e-6 * Math.abs(e) + 0.5 * Number.EPSILON * speed, `${what}: ${x} ${e}`);
            checked++;
        }
        // The means of the pressure system in the verbose text, to its four digits, and the strain state.
        const sent = (text, digits) => Number(Number(text).toExponential(digits));
        for (const r of at(30)) {
            const lines = run.stepText({ characteristicLength: 1, seconds: [1, 2, 3] }).trimEnd().split("\n"), last = l => l.split("=").at(-1);
            assert.equal(lines.length, 5);
            assert.equal(Number(lines[2].match(/RHS =([^,]*)/)[1]), sent(r[4], 3));
            assert.equal(Number(last(lines[3])), sent(r[6], 3));
            assert.equal(last(lines[4]), (1000 * r[3] / head[17]).toFixed(1));
            checked++;
        }
        for (const r of at(31)) {
            const strain = run.strainState(), quirks = options(head).compiledQuirks;
            for (let k = quirks ? 0 : 1; k < 4; k++) assert.deepEqual([Math.min, Math.max].map(f => f(...strain.map(s => s[k]))), [r[3 + k], r[7 + k]]);
            if (!quirks) assert.ok(strain.every(s => s[0] >= 0) && (step === 0) === strain.every(s => s[0] === 0));
            checked++;
        }
        if (rows10.length) {
            const b = run.record("boundary"), published = run.state().markers;
            for (const r of rows10) {
                const m = b[r[3]], what = `case ${id} step ${step} boundary ${r[3]}`;
                close(m.rho, r[4], what);
                close(m.pressure, r[5], what, pressureStep);
                close3(m.velocity, r.slice(6, 9), what);
                if (crm) {
                    close3(m.tauDiag, r.slice(9, 12), what);
                    close3(m.tauOff, r.slice(12, 15), what);
                }
                // CopySortedToOriginal publishes that boundary state after the step (walls with their velocity).
                const p = published[r[3]], seen = `${what} published`;
                close(p.rho, r[4], seen);
                close(p.pressure, r[5], seen, pressureStep);
                if (p.code === 0) close3(p.velocity, r.slice(6, 9), seen);
                if (crm) {
                    close3(p.tauDiag, r.slice(9, 12), seen);
                    close3(p.tauOff, r.slice(12, 15), seen);
                }
                checked++;
            }
        }
        if (rows11.length) {
            const x = run.record("rates");
            for (const r of rows11) {
                const m = x[r[3]], what = `case ${id} step ${step} rates ${r[3]}`;
                close3(m.derivVelRho, r.slice(4, 8), what);
                close3(m.shift, r.slice(8, 11), what);
                if (crm) {
                    close3(m.tauDiagRate, r.slice(11, 14), what);
                    close3(m.tauOffRate, r.slice(14, 17), what);
                }
                checked++;
            }
        }
        if (rows12.length) {
            const half = run.record("half");
            for (const r of rows12) { state(crm, half[r[3]], r.slice(4), `case ${id} step ${step} half ${r[3]}`); checked++; }
        }
        if (rows13.length) {
            const now = run.state().markers;
            for (const r of rows13) { state(crm, now[r[3]], r.slice(4), `case ${id} step ${step} state ${r[3]}`); checked++; }
        }
        if (fea) {
            const f = Object.values(run.meshForces()).map(l => l.flat());
            for (const r of at(25)) { close3(f[r[3] - 1][r[4]], r.slice(5, 8), `case ${id} step ${step} force on node ${r[3]} ${r[4]}`); checked++; }
        }
        for (const r of rows14) {
            const [l] = run.record("loads", r[3]), what = `case ${id} step ${step} load stage ${r[3]}`;
            close3(l.force, r.slice(4, 7), what);
            close3(l.torque, r.slice(7, 10), what);
            checked++;
        }
    }
    if (id === 18) {
        // PrintTimeSteps: each call of timeStep after a step logs the values of its row 20, here two calls for each step but the last.
        const lines = run.printTimeSteps().trimEnd().split("\n");
        const expected = mine.filter(r => r[0] === 20).flatMap(r => [r, r].map(r => [r[5], r[3], r[4]].map(x => Number(x.toPrecision(6))))).slice(0, -1);
        assert.equal(lines[0], "index,time_step,min_courant_viscous_time_step,min_acceleration_time_step");
        assert.deepEqual(lines.slice(1).map(l => l.split(",").map(Number)), expected.map((x, i) => [i, ...x]));
        assert.match(run.printStats(), new RegExp(`Quantity: time_step\n  Calls: ${expected.length}\n`));
    }
    if (fea) {
        run.setMeshStates(fea.states(steps));
        const { markers } = run.state();
        for (const r of mine.filter(r => r[0] === 26)) {
            close3(markers[r[2]].position, r.slice(3, 6), `case ${id} last mesh marker ${r[2]}`);
            close3(markers[r[2]].velocity, r.slice(6, 9), `case ${id} last mesh marker ${r[2]}`);
            checked++;
        }
    }
    assert.equal(checked, mine.length, `case ${id}: rows left unchecked`);
    console.log(`case ${id}: ${checked} rows, largest relative error ${current.largest()}`);
    return checked;
}

let checked = 0;
// Case 2 (d0 = 0.01 m, 131099 markers) is above the Wasm marker limit of 2^15 and is rejected; the native replay covers it.
for (const id of [0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31]) checked += await replayCase(id);
const caseRows = id => all.filter(r => r[1] === id);
const caseOptions = id => options(caseRows(id).find(r => r[0] === 1), caseRows(id).find(r => r[0] === 16));
// An unknown boundary method is refused.
await assert.rejects(createSphRun(module, { ...caseOptions(22), boundaryMethod: "none" }));
// Refused active domains leave the system unchanged: a negative size, an inverted box, an unknown body, a negative
// free-flow duration; a box 1 m away from the sphere leaves its markers out of the step, which is refused.
{
    const run = await createSphRun(module, caseOptions(17));
    const before = JSON.stringify(run.state());
    assert.throws(() => run.setActiveDomain([-0.1, 0.2, 0.2]));
    assert.throws(() => run.setActiveDomain([NaN, 0.2, 0.2]));
    assert.throws(() => run.setActiveDomainBody(0, { min: [0.1, 0, 0], max: [-0.1, 0, 0] }));
    assert.throws(() => run.setActiveDomainBody(1, { min: [0, 0, 0], max: [0, 0, 0] }));
    assert.throws(() => run.setFreeFlowDuration(-1));
    run.setActiveDomainBody(0, { min: [1, 1, 1], max: [1, 1, 1] });
    assert.throws(() => run.step(1e-4));
    assert.equal(JSON.stringify(run.state()), before);
}
// A delayed, truncated or empty pressure domain must fail even on a reuse step.
for (const center of [[0, 0, 0], [10, 10, 10]]) {
    const run = await createSphRun(module, caseOptions(30));
    run.setActiveDomainBody(0, { min: center, max: center });
    run.setFreeFlowDuration(1e-4);
    run.step(1e-4);
    const before = run.state(), counts = run.activeCounts();
    assert.throws(() => run.step(1e-4));
    assert.deepEqual(run.state(), before);
    assert.deepEqual(run.activeCounts(), counts);
    run.setActiveDomainBody(0, { min: [-1, -1, -1], max: [1, 1, 1] });
    run.step(1e-4);
}
// The ChTerrain queries of CRMTerrain on the moving patch of case 6 (GetHeight, GetPoint, GetNormal,
// GetCoefficientFriction); a system that is not a moving patch has none.
{
    const r6 = caseRows(6);
    const terrain = await createSphRun(module, options(r6.find(r => r[0] === 1), r6.find(r => r[0] === 16), r6.find(r => r[0] === 15), true));
    assert.deepEqual(terrain.terrainQuery([0.3, -0.2, 0.7]), { height: 0, point: [0.3, -0.2, 0], normal: [0, 0, 1], friction: 0 });
    assert.throws(() => terrain.terrainQuery([0, 0]));
    const plain = await createSphRun(module, caseOptions(17));
    assert.throws(() => plain.terrainQuery([0, 0, 0]));
}
let coupledPeak = 0;
// CRMTerrain::RegisterVehicle and Advance: case 6 with its wheel driven by a vehicle callback instead of setBody. Every
// marker, load and patch move is that of the replayed steps above, up to the rounding of the angular rates, which the
// multibody system holds in absolute axes; the callback gets the wheel loads of the last exchange.
{
    const r6 = caseRows(6), head = r6.find(r => r[0] === 1), dt = head[9];
    const make = () => createSphRun(module, options(head, r6.find(r => r[0] === 16), r6.find(r => r[0] === 15), true));
    const wheel = step => bodyState(wheelMotion(head.slice(22, 25), step, dt));
    const plain = await make();
    plain.setBody(0, wheel(0));
    const terrain = (await make()).registerVehicle([wheel(0)], (time, step, loads) => {
        assert.equal(step, dt);
        seen.push(loads);
        return [wheel(Math.round(time / dt) + 1)];
    }, { stepCfd: dt });
    const seen = [];
    let moved = 0;
    for (let step = 0; step < head[10]; step++) {
        assert.equal(terrain.synchronize(wheel(step).pos[0]), plain.synchronize(wheel(step).pos[0]));
        moved += Number(terrain.moved());
        plain.step(dt);
        plain.setBody(0, wheel(step + 1)); // the state exchange at the end of a coupling step
        terrain.advance(dt);
        const [a, b] = [plain.state(), terrain.state()];
        const what = `vehicle step ${step}`;
        a.markers.forEach((m, i) => {
            const n = b.markers[i];
            assert.equal(n.code, m.code, what);
            for (const key of ["position", "velocity", "tauDiag", "tauOff", "mcc"]) close3(n[key], m[key], `${what} ${key} ${i}`);
            for (const key of ["rho", "pressure", "viscosity"]) close(n[key], m[key], `${what} ${key} ${i}`);
        });
        close3(b.bodies[0].force, a.loads[0].force, `${what} force`);
        close3(b.bodies[0].torque, a.loads[0].torque, `${what} torque`);
        assert.deepEqual(b.bodies[0].position, wheel(step + 1).pos);
        checked += b.markers.length;
    }
    assert.ok(moved > 0 && seen.length === head[10]);
    assert.deepEqual(seen[0], [{ force: [0, 0, 0], torque: [0, 0, 0] }]);
    assert.ok(seen.at(-1)[0].force[2] !== 0);

    // A refused state or step keeps the terrain, and the run that was coupled is closed.
    const before = JSON.stringify(terrain.state());
    let states = [];
    const bad = await make();
    const other = bad.registerVehicle([wheel(0)], () => states, { stepCfd: dt });
    assert.throws(() => bad.step(dt));
    const start = JSON.stringify(other.state());
    for (states of [[], [wheel(1), wheel(1)], [{ ...wheel(1), pos: [NaN, 0, 0] }], null]) assert.throws(() => other.advance(dt));
    states = [wheel(1)];
    assert.throws(() => other.advance(0));
    assert.throws(() => other.advance(-dt));
    assert.throws(() => other.synchronize(NaN));
    assert.equal(JSON.stringify(other.state()), start);
    assert.equal(JSON.stringify(terrain.state()), before);
    const open = await make();
    assert.throws(() => open.registerVehicle([], () => [], { stepCfd: dt }));
    assert.throws(() => open.registerVehicle([wheel(0)], null, { stepCfd: dt }));
    assert.throws(() => open.registerVehicle([{ ...wheel(0), rot: [0, 0, 0, 0] }], () => [], { stepCfd: dt }));
    assert.throws(() => open.registerVehicle([wheel(0)], () => [], { stepCfd: 0 }));
    open.step(dt);
    const box = await createSphRun(module, caseOptions(17));
    assert.throws(() => box.registerVehicle([wheel(0)], () => [wheel(1)], { stepCfd: dt }));

    // A patch of 30,700 markers (of at most 2^15) at the widest support that its neighbor search admits.
    const setup = options(head, r6.find(r => r[0] === 16), r6.find(r => r[0] === 15), true), still = { pos: [0.1, 0.1, 2] };
    for (const [h, accepted] of [[1.6, true], [1.7, false]]) {
        const wide = await createSphRun(module, { ...setup, h: h * setup.spacing, patch: { buffer: 0.07, shift: 0.02 },
            box: { size: [0.25, 0.25, 0.25], sides: setup.box.sides } });
        assert.equal(wide.markers, 30700);
        const soil = wide.registerVehicle([still], () => [still], { stepCfd: 1e-5 });
        if (accepted) {
            for (let i = 0; i < 3; i++) soil.advance(1e-5);
            assert.equal(soil.synchronize(0.25), true);
            soil.advance(1e-5);
            coupledPeak = memory.buffer.byteLength;
            assert.ok(coupledPeak < 96 * 2 ** 20, `memory ${coupledPeak}`);
        } else {
            const start = JSON.stringify(soil.state());
            assert.throws(() => soil.advance(1e-5));
            assert.equal(JSON.stringify(soil.state()), start);
        }
    }
}
// The variable time step before the first step: the largest float for both limits and no current step size.
{
    const run = await createSphRun(module, caseOptions(17));
    const t = run.timeStep(true);
    assert.deepEqual(t, { courant: Number.MAX_VALUE, acceleration: Number.MAX_VALUE, current: null });
    assert.equal(run.printStats(), "\n=== Quantity Statistics ===\n");
    assert.throws(() => run.printTimeSteps(), /'time_step' not found/);
    assert.throws(() => run.timeStep(1));
}
await assert.rejects(createSphRun(module, caseOptions(2)));
// ChFsiSystemSPH::AddRigidBody with explicit markers: points in a frame against the same points in body axes.
{
    const head = caseRows(24).find(r => r[0] === 1), half = Math.SQRT1_2, points = [0, 1, 2, 3, 4, 5, 6, 7].map(i => [i & 1, i >> 1 & 1, i >> 2].map(x => 0.02 * x));
    const body = { pos: head.slice(22, 25), velocity: [0.1, 0.2, -0.3], angularVelocity: [1, -2, 0.5] };
    const [a, b] = [await createSphRun(module, caseOptions(24)), await createSphRun(module, caseOptions(24))];
    const id = a.addRigidBody(points.map(([x, y, z]) => [0.02 - y, x, z]), body), before = b.markers;
    // A quarter turn about z.
    assert.equal(b.addRigidBody(points, body, { pos: [0.02, 0, 0], rot: [half, 0, 0, half] }), id);
    assert.equal(b.markers, before + 8);
    for (const run of [a, b]) run.step(1e-4);
    const [p, q] = [a, b].map(run => run.state());
    p.markers.forEach((m, i) => { close3(q.markers[i].position, m.position, "explicit markers"); close3(q.markers[i].velocity, m.velocity, "explicit markers"); });
    close3(q.loads[id].force, p.loads[id].force, "explicit markers");
    assert.ok(Math.max(...p.loads[id].force.map(Math.abs)) > 1e-3);
    const kept = JSON.stringify(b.state());
    assert.throws(() => b.addRigidBody(points, body));
    assert.throws(() => a.addRigidBody([], body));
    assert.equal(JSON.stringify(b.state()), kept);
}
// Refused mesh input leaves the system unchanged: states of other sizes, not finite or of no length, EXACT without directions,
// boxes of unknown meshes or inverted, points that are not finite; the boundary and the directions are fixed by the first step.
{
    const mine = caseRows(24), fea = feaMeshes(mine, 1e-4), config = { ...caseOptions(24), meshes: fea.surfaces };
    const run = await createSphRun(module, config), good = fea.states(0), before = JSON.stringify([run.state(), run.meshForces()]);
    const cable = change => ({ ...good, meshes1D: [{ ...good.meshes1D[0], ...change }, good.meshes1D[1]] });
    const box = { min: [0, 0, 0], max: [0, 0, 0] };
    const bad = [() => run.setMeshStates({}), () => run.setMeshStates({ ...good, meshes2D: good.meshes2D.slice(1) }),
        () => run.setMeshStates(cable({ pos: Array(3).fill([0, 0, 0]) })), () => run.setMeshStates(cable({ vel: Array(3).fill([0, Infinity, 0]) })),
        () => run.setMeshStates(cable({ acc: [[0, 0, 0]] })), () => run.useNodeDirections("exact"), () => run.useNodeDirections("curved"),
        () => run.setActiveDomainMesh1D(2, box), () => run.setActiveDomainMesh2D(0, { min: [1, 0, 0], max: [0, 0, 0] }),
        () => run.addFsiBoundary([[0, NaN, 0]]), () => run.addFsiBoundary(Array(2 ** 15).fill([0, 0, 0]))];
    for (const [k, f] of bad.entries()) {
        assert.throws(f, `refusal ${k}`);
        assert.equal(JSON.stringify([run.state(), run.meshForces()]), before, `refusal ${k}`);
    }
    run.step(1e-4);
    assert.throws(() => run.addFsiBoundary([[0, 0, 0.5]]));
    assert.throws(() => run.useNodeDirections("none"));
    const surface = fea.surfaces[0];
    for (const m of [{ ...surface, pattern: "CENTERED" }, { ...surface, nodes: surface.nodes.slice(1) }, { ...surface, average: false },
        { ...surface, nodes: [surface.nodes[0], surface.nodes[0], surface.nodes[2]] }])
        await assert.rejects(createSphRun(module, { ...config, meshes: [m, ...fea.surfaces.slice(1)] }));
    await assert.rejects(createSphRun(module, { ...config, meshes: Array(65).fill(surface) }));
}

// Rejections leave the system unchanged: a bad step, an unknown body, a non-finite body state, a missing record.
// The Cam-Clay patch of case 6 with the defaults of CRMTerrain (no compiled quirks), without the wheel: a move puts the
// rear slab on the grid ahead of the front with the reset state of togrid_op, its MCC state (pcEvSv) included, and
// leaves the other particles as they were. sph_run.rs checks the same reset with the compiled quirks.
{
    const head = all.find(r => r[0] === 1 && r[1] === 6);
    const patch = await createSphRun(module, { ...options(head, null, null, true), compiledQuirks: false, patch: { buffer: 0.07, shift: 0.02 } });
    const before = patch.state();
    const depthIndex = z => Math.round(z / head[5]);
    const initialMccByDepth = new Map(before.markers.slice(0, before.fluid).map(m => [depthIndex(m.position[2]), m.mcc]));
    assert.equal(patch.synchronize(0.2), true);
    const after = patch.state();
    let moved = 0;
    after.markers.slice(0, after.fluid).forEach((m, i) => {
        if (m.position[0] > 0.2 + 1e-9) {
            assert.deepEqual([m.velocity, m.rho, m.pressure, m.viscosity, m.tauDiag, m.tauOff],
                [[0, 0, 0], head[16], 0, head[17], [0, 0, 0], [0, 0, 0]], `moved particle ${i}`);
            const initialMcc = initialMccByDepth.get(depthIndex(m.position[2]));
            assert.ok(initialMcc, `initial Cam-Clay state for moved particle ${i}`);
            close3(m.mcc, initialMcc, `moved particle ${i} Cam-Clay state`);
            moved++;
        }
    });
    assert.equal(moved, 3 * 11 * 9);
    assert.ok(before.markers.slice(0, before.fluid).every(m => m.mcc[0] > 0));
}

const base = options(all.find(r => r[0] === 1 && r[1] === 3));
const run = await createSphRun(module, base);
const before = JSON.stringify(run.state());
assert.throws(() => run.step(-1));
assert.throws(() => run.synchronize(0));
assert.throws(() => run.setBody(0, { pos: [0, 0, 0] }));
assert.throws(() => run.record("rates"));
run.step(1e-4);
assert.throws(() => run.record("boundary"));
const after = run.state();
assert.notEqual(JSON.stringify(after), before);
const sphere = await createSphRun(module, caseOptions(0));
const held = JSON.stringify(sphere.state());
assert.throws(() => sphere.setBody(0, { pos: [NaN, 0, 0] }));
assert.throws(() => sphere.setBody(1, { pos: [0, 0, 0] }));
assert.equal(JSON.stringify(sphere.state()), held);
assert.throws(() => sphere.record("half"));
for (const bad of [{ problem: "gas" }, { integrator: "rk4" }, { spacing: -1 }, { box: { size: [-1, 1, 1], sides: SIDES } },
    { bodies: Array(65).fill({ pos: [0, 0, 0], shapes: [] }) }, { shifting: { method: "none" } },
    // An inverted or empty domain, a periodic axis of fewer than 3 cells, a negative or too large re-initialization
    // count.
    { domain: { min: [1, 0, 0], max: [0, 1, 1] } }, { domain: { min: [0, 0, 0], max: [1, 1, 0] } },
    { domain: { min: [-1, -1, -1], max: [1, 1, -0.9], periodic: [false, false, true] } },
    { domain: { min: [0, 0, 0], max: [1, 1, 1], periodic: [1, 0, 0] } }, { densityReinitSteps: -1 },
    { densityReinitSteps: 2 ** 31 }]) {
    await assert.rejects(createSphRun(module, { ...base, ...bad }));
}

// The largest accepted system holds 2^15 markers (a 32^3 fluid box without walls) and takes a step below 96 MiB;
// one more row of markers is rejected.
const big = { problem: "cfd", spacing: 1, soundSpeed: 10, layers: 1, box: { size: [31, 31, 31], sides: 0 } };
const largestRun = await createSphRun(module, big);
assert.equal(largestRun.markers, 2 ** 15);
largestRun.step(1e-3, { record: true });
assert.equal(largestRun.record("rates").length, 2 ** 15);
const peak = memory.buffer.byteLength;
assert.ok(peak < 96 * 2 ** 20, `memory ${peak}`);
await assert.rejects(createSphRun(module, { ...big, box: { size: [32, 31, 31], sides: 0 } }));
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20);
// The memory grows with h / spacing through the neighbor lists. The widest support that the 2^22 neighbor entries of one
// search admit for 2^15 Cam-Clay markers (h = 1.55 spacings) takes a recorded step below 96 MiB; at h = 1.6 spacings the
// search refuses the step before allocating its lists, and the state is unchanged.
let widest = 0;
for (const [h, accepted] of [[1.55, true], [1.6, false]]) {
    const wide = await createSphRun(module, { ...big, problem: "crm", granular: { rheology: "mcc" }, h, zeroHeight: 40 });
    const start = JSON.stringify(wide.state());
    if (accepted) {
        wide.step(1e-4, { record: true });
        assert.equal(wide.record("rates").length, 2 ** 15);
        widest = memory.buffer.byteLength;
        assert.ok(widest < 96 * 2 ** 20, `memory ${widest}`);
    } else {
        assert.throws(() => wide.step(1e-4, { record: true }));
        assert.equal(JSON.stringify(wide.state()), start);
        assert.ok(memory.buffer.byteLength < 96 * 2 ** 20);
    }
}
// The implicit step holds six values per neighbor entry and accepts 2^19 entries in Wasm (isph::MAX_ENTRIES). A 24^3
// fluid box (13824 markers, at most 33 entries each at h = spacing) steps below 96 MiB; the largest system (2^15 markers,
// about 2^20 entries) is refused at the step, before the operators are allocated, and keeps its state.
let implicitPeak = 0;
for (const [size, accepted] of [[23, true], [31, false]]) {
    const run = await createSphRun(module, { ...big, integrator: "implicit", implicit: { maxIter: 20 }, box: { size: [size, size, size], sides: 0 } });
    const start = JSON.stringify(run.state());
    if (accepted) {
        run.step(1e-3, { record: true });
        assert.equal(run.record("solves").pressure.iterations, 20);
        implicitPeak = memory.buffer.byteLength;
        assert.ok(implicitPeak < 96 * 2 ** 20, `memory ${implicitPeak}`);
    } else {
        assert.throws(() => run.step(1e-3));
        assert.equal(JSON.stringify(run.state()), start);
    }
}
// The work of one implicit step is bounded too (isph::MAX_WORK = 1000 x 2^19 entries times iterations in Wasm): the 24^3 box
// takes the default 1000 sweeps of the pressure iteration under the default tolerance 0 (about 1.2 s), and 2000 are
// refused at the step with the state unchanged.
for (const [maxIter, accepted] of [[1000, true], [2000, false]]) {
    const run = await createSphRun(module, { ...big, integrator: "implicit", implicit: { maxIter }, box: { size: [23, 23, 23], sides: 0 } });
    const start = JSON.stringify(run.state());
    if (accepted) {
        run.step(1e-3, { record: true });
        assert.equal(run.record("solves").pressure.iterations, 1000);
    } else {
        assert.throws(() => run.step(1e-3));
        assert.equal(JSON.stringify(run.state()), start);
    }
}
await assert.rejects(createSphRun(module, { ...big, integrator: "implicit", implicit: { maxIter: 10001 } }));
// The solver choice of SphForceISPH: BiCGStab and GMRES reach the pressure of the converged Jacobi iteration, and a solver
// type without an implementation takes that iteration (see every_linear_solver_reaches_the_converged_pressure of sph_run.rs).
{
    const solved = async implicit => {
        const run = await createSphRun(module, { spacing: 0.1, layers: 2, box: { size: [0.6, 0.6, 0.6] }, integrator: "implicit", implicit });
        run.step(1e-3, { record: true });
        return { state: run.state(), ...run.record("solves") };
    };
    const jacobi = await solved({ maxIter: 5000 });
    assert.ok(jacobi.pressure.residual < 1e-9 && jacobi.densityError > 0);
    const pressures = s => s.state.markers.slice(0, s.state.fluid).map(m => m.pressure), top = Math.max(...pressures(jacobi).map(Math.abs));
    for (const solver of ["BICGSTAB", "GMRES"]) {
        const krylov = await solved({ solver, relTol: 1e-13, maxIter: 5000 });
        assert.ok(krylov.pressure.iterations < jacobi.pressure.iterations);
        pressures(krylov).forEach((p, i) => assert.ok(Math.abs(p - pressures(jacobi)[i]) < 1e-9 * top, `${solver} ${i}`));
    }
    assert.deepEqual(await solved({ solver: "SAP", relTol: 1e-13, maxIter: 5000 }), jacobi);
    await assert.rejects(solved({ solver: "PCG" }));
    await assert.rejects(solved({ relTol: -1 }));
}
await assert.rejects(createSphRun(module, { ...big, problem: "crm", integrator: "implicit" }));
// CheckSPHParameters: a granular problem takes an artificial viscosity and a positive specific volume.
// The defaults of SPHParameters and ElasticMaterialProperties (ChFsiFluidSystemSPH.cpp:580-592 and :636-662).
{
    const tank = { spacing: 0.05, h: 0.06, zeroHeight: 0.2, box: { size: [0.2, 0.2, 0.2], sides: SIDES }, velocity: [0.5, 0, 0] };
    const after = async options => {
        const run = await createSphRun(module, { ...tank, ...options });
        for (let k = 0; k < 3; k++) run.step(1e-3);
        return run.state().markers;
    };
    const diffusion = v => ({ shifting: { method: "diffusion", ...v } });
    const mu = v => ({ problem: "crm", granular: v });
    assert.deepEqual(await after(diffusion({})), await after({ ...diffusion({ a: 1, afsm: 2.9, afst: 2 }), freeSurfaceThreshold: 2.4 }));
    assert.deepEqual(await after(mu({})), await after({ ...mu({ muS: 0.7, mu2: 0.7 }), freeSurfaceThreshold: 2.4 }));
    assert.notDeepEqual(await after(mu({})), await after(mu({ muS: 0.8, mu2: 0.8 })));
    assert.notDeepEqual(await after(diffusion({})), await after(diffusion({ afsm: 3 })));
}

for (const bad of [{ viscosityMethod: "laminar" }, { granular: { muS: 0.7, mu2: 0.6 } }, { granular: { rheology: "mcc", mccVLambda: -2 } }])
    await assert.rejects(createSphRun(module, { ...big, problem: "crm", zeroHeight: 40, ...bad }));
await assert.rejects(createSphRun(module, { ...big, proximitySearchSteps: 0 }));
await assert.rejects(createSphRun(module, { ...big, proximitySearchSteps: 1.5 }));
// Issue #1024 / #966: fluid markers > 40h outside a non-periodic domain axis fail step() unchanged,
// markers outside by <= 40h stay excluded (zeroed velocity), BCE markers remain exempt, and periodic axes keep wrapping.
{
    const base = { spacing: 0.05, h: 0.05, layers: 2, domain: { min: [-0.5, -0.5, -0.5], max: [0.5, 0.5, 0.5], periodic: [false, false, false] } };
    const near = await createSphRun(module, { ...base, velocity: [1, 2, 3], box: { size: [0.05, 0.05, 0.05], pos: [2.0, 0, 0], sides: 0 } });
    const nearBefore = near.state().markers.map(m => m.position);
    near.step(1e-4);
    const nearAfter = near.state().markers;
    nearAfter.forEach((m, i) => {
        assert.deepEqual(m.position, nearBefore[i]);
        assert.deepEqual(m.velocity, [0, 0, 0]);
    });
    const far = await createSphRun(module, { ...base, velocity: [1, 2, 3], box: { size: [0.05, 0.05, 0.05], pos: [3.0, 0, 0], sides: 0 } });
    const farBefore = JSON.stringify(far.state());
    assert.throws(() => far.step(1e-4));
    assert.equal(JSON.stringify(far.state()), farBefore);
    const bceFar = await createSphRun(module, {
        ...base, box: { size: [0.1, 0.1, 0.1], pos: [0, 0, 0], sides: 0 },
        bodies: [{ pos: [10, 0, 0], shapes: [{ kind: "sphere", radius: 0.05 }] }],
    });
    bceFar.step(1e-4);
}
console.log(`sph_run: ${checked} rows, largest relative error ${largest()}, memory at the largest system ${peak} bytes, ${widest} at the widest support, ${implicitPeak} for the implicit step, ${coupledPeak} for a coupled patch`);
