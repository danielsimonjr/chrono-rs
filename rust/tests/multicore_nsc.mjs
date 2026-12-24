// 50 compiled ChSystemMulticoreNSC steps of a settling stack and a slope
// (multicore-nsc.csv) replayed through Wasm. Initial poses come from row 0
// of each scene, so that no trigonometry of the JavaScript engine enters.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-nsc.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 102);

// Declared before any comparison: the native replay agrees bit for bit;
// the bound leaves room for sin and cos of the rotation increment.
const TOL = 1e-12;
const STEP = 0.005;
// ReportAllContacts and the per-body forces of multicore-contacts.csv every
// 10 steps, with the tolerance above (forces relative to the largest of
// their row, 1 N at least).
const contactCsv = (await readFile(new URL("multicore-contacts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
function compareContacts(sys, scene, step) {
    const rowsOf = kind => contactCsv.filter(r => r[0] === scene && r[1] === step && r[2] === kind);
    const expected = rowsOf(0);
    const report = sys.contacts();
    assert.equal(report.length, expected.length, `scene ${scene} step ${step}`);
    let largest = 0;
    report.forEach((c, i) => {
        const row = expected[i];
        assert.deepEqual(c.bodies, row.slice(4, 6));
        const scale = row.slice(23).reduce((m, x) => Math.max(m, Math.abs(x)), 1);
        [...c.pointA, ...c.pointB, ...c.plane, c.distance, c.effectiveRadius, ...c.force, ...c.torque].forEach((v, j) => {
            const e = Math.abs(v - row[6 + j]) / (j >= 17 ? scale : Math.max(1, Math.abs(row[6 + j])));
            largest = Math.max(largest, e);
            assert.ok(e < TOL, `scene ${scene} step ${step} contact ${i} value ${j}: ${v} vs ${row[6 + j]}`);
        });
    });
    for (const row of rowsOf(1)) {
        const f = sys.contactForces()[row[3]];
        [...f.force, ...f.torque].forEach((v, j) =>
            assert.ok(Math.abs(v - row[4 + j]) <= TOL * Math.max(1, Math.abs(row[4 + j])), `body ${row[3]}: ${v}`));
    }
    return [report.length, largest];
}


const material = (friction, compliance = 0, rolling = 0, spinning = 0) => ({
    friction, compliance, complianceT: compliance, rolling, spinning,
    complianceRolling: compliance, complianceSpinning: compliance,
});
const pose = (row, i) => ({
    position: row.slice(5 + 13 * i, 8 + 13 * i), rotation: row.slice(8 + 13 * i, 12 + 13 * i),
    velocity: row.slice(12 + 13 * i, 15 + 13 * i),
});

function scene(index, extra = {}) {
    const row = rows[51 * index];
    const unit = [1, 0, 0, 0];
    if (index === 0) {
        const ground = {
            fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material: material(.6) }],
        };
        const cubes = [0, 1, 2].map(k => ({
            mass: 1 + .2 * k, inertia: [.0067, .0067, .0067], ...pose(row, 1 + k),
            shapes: [{ type: "box", size: [.1, .1, .1], material: material(.5) }],
        }));
        const balls = [0, 1].map(k => ({
            mass: .5, inertia: [.002, .002, .002], ...pose(row, 4 + k),
            shapes: [{ type: "sphere", size: [.1], material: material(.3, 1e-5) }],
        }));
        return createMulticoreSystem(module, {
            envelope: .005, mode: "sliding", iterations: { normal: 0, sliding: 60, spinning: 0 },
            bodies: [ground, ...cubes, ...balls], ...extra,
        });
    }
    const tilt = pose(row, 1).rotation;
    const ballMat = material(.7, 0, .02, .01);
    const ground = {
        fixed: true,
        shapes: [{ type: "box", size: [2, 1, .1], position: [0, 0, -.1], rotation: tilt, material: material(.4, 0, .03, .02) }],
    };
    const ball = { mass: .8, inertia: [.0032, .0032, .0032], ...pose(row, 1), shapes: [{ type: "sphere", size: [.1], material: ballMat }] };
    const cube = {
        mass: 1.5, inertia: [.004, .005, .006], products: [.0004, -.0002, .0003], ...pose(row, 2), angularVelocity: [0, 0, 1.2],
        shapes: [{ type: "box", size: [.08, .06, .08], material: material(.25, 2e-6) }],
    };
    const small = {
        mass: .3, inertia: [.00048, .00048, .00048], ...pose(row, 3), angularVelocity: [0, 2, 0],
        shapes: [{ type: "sphere", size: [.06], material: ballMat }],
    };
    assert.deepEqual(pose(row, 3).rotation, unit);
    return createMulticoreSystem(module, {
        envelope: .005, mode: "spinning", iterations: { normal: 15, sliding: 25, spinning: 25 }, alpha: 0,
        recoverySpeed: .3, solver: "bb", bodies: [ground, ball, cube, small], ...extra,
    });
}

let worst = 0, reports = 0, worstContact = 0;
for (const index of [0, 1]) {
    const sys = await scene(index);
    assert.deepEqual(sys.contacts(), []);
    for (let k = 1; k <= 50; ++k) {
        const row = rows[51 * index + k];
        const out = sys.step(STEP);
        assert.deepEqual([out.contacts, out.iterations], row.slice(2, 4), `scene ${index} step ${k}`);
        assert.ok(Math.abs(out.residual - row[4]) <= TOL * Math.abs(row[4]), `${out.residual} vs ${row[4]}`);
        const state = out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
        assert.equal(state.length, row.length - 5);
        state.forEach((v, j) => {
            const e = Math.abs(v - row[5 + j]);
            worst = Math.max(worst, e);
            assert.ok(e < TOL, `scene ${index} step ${k} value ${j}: ${v} vs ${row[5 + j]}`);
        });
        if (k % 10 === 0) {
            const [n, e] = compareContacts(sys, index, k);
            reports += n;
            worstContact = Math.max(worstContact, e);
        }
    }
    // Contact forces act in pairs: the forces on all bodies cancel, and the
    // floor or slope pushes down with about the weight of what rests on it.
    const forces = sys.contactForces();
    assert.equal(forces.length, index === 0 ? 6 : 4);
    for (const axis of [0, 1, 2]) assert.ok(Math.abs(forces.reduce((s, f) => s + f.force[axis], 0)) < 1e-9);
    assert.ok(forces[0].force[2] < (index === 0 ? -0.9 * 4.6 * 9.81 : 0));
}

// The settings field alone: the documented step uses it, the compiled one
// keeps APGD until ChangeSolverType.
const field = await scene(1, { solver: undefined, settingsSolver: "bb" });
assert.equal(field.step(STEP).residual, rows[52][4]);
const compiled = await scene(1, { solver: undefined, settingsSolver: "bb", compiledQuirks: true });
const apgd = await scene(1, { solver: undefined, settingsSolver: "apgd" });
assert.deepEqual(compiled.step(STEP), apgd.step(STEP));

// Rejections leave the state unchanged.
const sys = await scene(0);
const first = sys.step(STEP);
for (const dt of [0, -1, NaN, Infinity]) assert.throws(() => sys.step(dt));
await assert.rejects(scene(0, { mode: "rolling" }));
await assert.rejects(scene(0, { iterations: { sliding: 10001 } }));
await assert.rejects(scene(0, { bodies: [{ mass: -1 }] }));
await assert.rejects(scene(0, { bodies: [{ shapes: [{ type: "sphere", size: [-1] }] }] }));
await assert.rejects(scene(0, { bodies: [{ shapes: Array(65).fill({ type: "sphere", size: [1] }) }] }));
const again = await scene(0);
again.step(STEP);
assert.deepEqual(sys.step(STEP), again.step(STEP));
assert.ok(first.time > 0);

// The contact limit of one Wasm step: 2048 boxes on a floor make 8192
// contacts, the most accepted; one more box is refused. A 64 x 64 grid keeps
// the broadphase within its pair budget.
async function boxes(count) {
    const floor = { fixed: true, shapes: [{ type: "box", size: [60, 60, .1], position: [0, 0, -.1], material: material(.5) }] };
    const list = Array.from({ length: count }, (_, i) => ({
        mass: 1, inertia: [.01, .01, .01], position: [(i % 64) * .5 - 16, Math.floor(i / 64) * .5 - 16, .1],
        shapes: [{ type: "box", size: [.1, .1, .1], material: material(.5) }],
    }));
    return createMulticoreSystem(module, {
        envelope: .005, bins: [64, 64, 1], bodies: [floor, ...list], iterations: { sliding: 5 },
    });
}
const most = await boxes(2048);
const big = most.step(STEP);
assert.equal(big.contacts, 8192);
assert.equal(most.contacts().length, 8192);
const mib = most.memory() / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);
const over = await boxes(2049);
assert.throws(() => over.step(STEP));

// A layer of 16384 separate spheres, the most bodies, 128 along X at 0.3 m:
// every sphere fills the ten bins of the default grid across the layer (14
// million pair tests). In a single bin the layer passes the test budget and
// the step is refused with the state kept.
const layer = bins => ({
    ...(bins && { bins }), iterations: { sliding: 5 },
    bodies: Array.from({ length: 16384 }, (_, i) => ({
        position: [.3 * (i % 128), .3 * Math.floor(i / 128), 0], shapes: [{ type: "sphere", size: [.1] }],
    })),
});
const wide = await createMulticoreSystem(module, layer());
const fallen = wide.step(STEP);
assert.deepEqual([fallen.contacts, fallen.bodies.length], [0, 16384]);
assert.ok(fallen.bodies.every(b => b.velocity[2] === -9.81 * STEP));
const layerMib = wide.memory() / 2 ** 20;
assert.ok(layerMib < 96, `${layerMib} MiB`);
const crowded = await createMulticoreSystem(module, layer([1, 1, 1]));
assert.throws(() => crowded.step(STEP), RangeError);
await assert.rejects(createMulticoreSystem(module, { bodies: Array(16385).fill({}) }), RangeError);
assert.equal(reports, 110);
console.log(`multicore NSC: 100 steps, largest error ${worst}; ${reports} contact reports, largest error ${worstContact}; 8192 contacts in ${mib} MiB, 16384 spheres in ${layerMib} MiB`);
