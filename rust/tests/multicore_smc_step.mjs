// 50 compiled ChSystemMulticoreSMC steps of a settling stack, a slope and
// two bouncing spheres (multicore-smc-step.csv) and 80 of a box rolling on
// four corners (multicore-smc-roll.csv) replayed through Wasm.
// Initial poses come from row 0 of each scene, so that no trigonometry of
// the JavaScript engine enters.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-smc-step.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 153);

// Declared before any comparison: the native replay agrees bit for bit;
// the bound leaves room for sin, cos, sqrt and pow. Forces are compared
// relative to the largest force of their row (absolute below 1 N).
const TOL = 1e-12;
const STEP = 5e-4;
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


// The Mat record of the generator.
const material = (friction, restitution, young, poisson, rolling, spinning, adhesion, adhesionDmt, adhesionPerko,
    kn = 2e5, kt = 2e5, gn = 40, gt = 20) =>
    ({ friction, restitution, young, poisson, rolling, spinning, adhesion, adhesionDmt, adhesionPerko, kn, kt, gn, gt });
const pose = (row, i) => ({
    position: row.slice(4 + 13 * i, 7 + 13 * i), rotation: row.slice(7 + 13 * i, 11 + 13 * i),
    velocity: row.slice(11 + 13 * i, 14 + 13 * i),
});
// ChQuaternion::Rotate.
function rotate([w, x, y, z], [ax, ay, az]) {
    const [e0e0, e1e1, e2e2, e3e3] = [w * w, x * x, y * y, z * z];
    const [e0e1, e0e2, e0e3, e1e2, e1e3, e2e3] = [w * x, w * y, w * z, x * y, x * z, y * z];
    return [
        ((e0e0 + e1e1) * 2 - 1) * ax + ((e1e2 - e0e3) * 2) * ay + ((e1e3 + e0e2) * 2) * az,
        ((e1e2 + e0e3) * 2) * ax + ((e0e0 + e2e2) * 2 - 1) * ay + ((e2e3 - e0e1) * 2) * az,
        ((e1e3 - e0e2) * 2) * ax + ((e2e3 + e0e1) * 2) * ay + ((e0e0 + e3e3) * 2 - 1) * az,
    ];
}
const ground = (size, mat, tilt = [1, 0, 0, 0]) => ({
    mass: 100, fixed: true,
    shapes: [{ type: "box", size, position: rotate(tilt, [0, 0, -.1]), rotation: tilt, material: mat }],
});

function scene(index, extra = {}) {
    const row = rows[51 * index];
    if (index === 0) {
        const cube = material(.5, .4, 2e7, .25, 0, 0, .05, 0, 0);
        const ball = material(.3, .5, 5e6, .35, .02, .01, 0, 0, 0);
        const cubes = [0, 1, 2].map(k => ({
            mass: 1 + .2 * k, inertia: [.0067, .0067, .0067], ...pose(row, 1 + k),
            shapes: [{ type: "box", size: [.1, .1, .1], material: cube }],
        }));
        const balls = [0, 1].map(k => ({
            mass: .5, inertia: [.002, .002, .002], ...pose(row, 4 + k), angularVelocity: [0, 0, .5 * k],
            shapes: [{ type: "sphere", size: [.1], material: ball }],
        }));
        return createMulticoreSmcSystem(module, {
            model: "hertz", displacement: "multistep", adhesion: "constant",
            bodies: [ground([2, 2, .1], material(.6, .3, 1e7, .3, 0, 0, 0, 0, 0)), ...cubes, ...balls], ...extra,
        });
    }
    if (index === 1) {
        const tilt = pose(row, 1).rotation;
        const ball = material(.7, .3, 1e7, .3, 0, 0, 0, .1, 0, 2e5, 1e5, 600, 200);
        const slope = ground([2, 1, .1], material(.4, .3, 1e7, .3, 0, 0, 0, .2, 0, 1e5, 8e4, 400, 300), tilt);
        const bodies = [
            slope,
            { mass: .8, inertia: [.0032, .0032, .0032], ...pose(row, 1), shapes: [{ type: "sphere", size: [.1], material: ball }] },
            {
                mass: 1.5, inertia: [.004, .005, .006], products: [.0004, -.0002, .0003], ...pose(row, 2),
                angularVelocity: [0, 0, 1.2],
                shapes: [{ type: "box", size: [.08, .06, .08], material: material(.25, .3, 1e7, .3, 0, 0, 0, 0, 0, 1.5e5, 1.2e5, 500, 250) }],
            },
            {
                mass: .3, inertia: [.00048, .00048, .00048], ...pose(row, 3), angularVelocity: [0, 2, 0],
                shapes: [{ type: "sphere", size: [.06], material: ball }],
            },
        ];
        return createMulticoreSmcSystem(module, {
            model: "hooke", displacement: "onestep", adhesion: "dmt", materialProperties: false, characteristicSpeed: .5,
            fullInertia: false, bodies, ...extra,
        });
    }
    const ball = material(.4, .7, 1e6, .3, .01, 0, 0, 0, .2);
    const bodies = [
        ground([1, 1, .1], material(.5, .6, 2e6, .3, 0, 0, 0, 0, .5)),
        { mass: .1, inertia: [1e-4, 1e-4, 1e-4], ...pose(row, 1), angularVelocity: [0, 3, 0], shapes: [{ type: "sphere", size: [.05], material: ball }] },
        { mass: .12, inertia: [1.2e-4, 1.2e-4, 1.2e-4], ...pose(row, 2), angularVelocity: [1, 0, 0], shapes: [{ type: "sphere", size: [.05], material: ball }] },
    ];
    return createMulticoreSmcSystem(module, {
        model: "flores", displacement: "multistep", adhesion: "perko", bodies, ...extra,
    });
}

const compare = (out, forces, row, what) => {
    const state = out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
    const n = out.bodies.length;
    assert.equal(row.length, 4 + 19 * n, what);
    let worst = [0, 0];
    state.forEach((v, j) => {
        const e = Math.abs(v - row[4 + j]);
        worst[0] = Math.max(worst[0], e);
        assert.ok(e < TOL, `${what} value ${j}: ${v} vs ${row[4 + j]}`);
    });
    const expected = row.slice(4 + 13 * n);
    const scale = expected.reduce((m, x) => Math.max(m, Math.abs(x)), 1);
    forces.flatMap(f => [...f.force, ...f.torque]).forEach((v, j) => {
        const e = Math.abs(v - expected[j]) / scale;
        worst[1] = Math.max(worst[1], e);
        assert.ok(e < TOL, `${what} force ${j}: ${v} vs ${expected[j]}`);
    });
    return worst;
};

let worst = [0, 0];
for (const index of [0, 1, 2]) {
    const sys = await scene(index);
    for (let k = 1; k <= 50; ++k) {
        const row = rows[51 * index + k];
        const out = sys.step(STEP);
        assert.deepEqual([out.contacts, out.overflows], row.slice(2, 4), `scene ${index} step ${k}`);
        const [s, f] = compare(out, sys.contactForces(), row, `scene ${index} step ${k}`);
        worst = [Math.max(worst[0], s), Math.max(worst[1], f)];
    }
}

// The contact reports of the stack and the slope (scenes 2 and 3 of the
// table) with the compiled frame of the torque.
let reports = 0, worstContact = 0;
for (const index of [0, 1]) {
    const sys = await scene(index, { compiledQuirks: true });
    for (let k = 1; k <= 50; ++k) {
        sys.step(STEP);
        if (k % 10 === 0) {
            const [n, e] = compareContacts(sys, index + 2, k);
            reports += n;
            worstContact = Math.max(worstContact, e);
        }
    }
}
assert.equal(reports, 106);

// multicore-smc-roll.csv: a box on four corners with rolling and spinning
// friction. Its four contacts share one history slot whose compiled
// duration grows a step per contact point (compiledQuirks); the documented
// duration grows once per step and moves the box otherwise.
const rollRows = (await readFile(new URL("multicore-smc-roll.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rollRows.length, 81);
const rollingBox = compiledQuirks => createMulticoreSmcSystem(module, {
    model: "hertz", displacement: "multistep", adhesion: "constant", compiledQuirks,
    bodies: [
        ground([2, 2, .1], material(.6, .3, 1e7, .3, .2, .1, 0, 0, 0)),
        {
            mass: 1, inertia: [.0067, .0067, .0067], ...pose(rollRows[0], 1), angularVelocity: [.3, .2, .8],
            shapes: [{ type: "box", size: [.1, .1, .1], material: material(.5, .4, 2e7, .25, .2, .1, 0, 0, 0) }],
        },
    ],
});
const rollCompiled = await rollingBox(true);
const rollDocumented = await rollingBox(false);
let rollWorst = [0, 0], parted = 0;
for (let k = 1; k <= 80; ++k) {
    const out = rollCompiled.step(STEP);
    assert.deepEqual([out.contacts, out.overflows], rollRows[k].slice(2, 4), `roll step ${k}`);
    const [s, f] = compare(out, rollCompiled.contactForces(), rollRows[k], `roll step ${k}`);
    rollWorst = [Math.max(rollWorst[0], s), Math.max(rollWorst[1], f)];
    const mine = rollDocumented.step(STEP);
    if (!parted && JSON.stringify(mine.bodies) !== JSON.stringify(out.bodies)) parted = k;
}
assert.equal(parted, 2);

// Rejections leave the state unchanged: the replay goes on as compiled.
const sys = await scene(0);
sys.step(STEP);
for (const dt of [0, -1, NaN, Infinity]) assert.throws(() => sys.step(dt));
compare(sys.step(STEP), sys.contactForces(), rows[2], "after rejections");
await assert.rejects(scene(0, { model: "spring" }));
await assert.rejects(scene(0, { model: "flores", characteristicSpeed: 0 }));
await assert.rejects(scene(0, { minSlipSpeed: -1 }));
await assert.rejects(scene(0, { bodies: [{ mass: -1 }] }));
await assert.rejects(scene(0, { bodies: [{ shapes: [{ type: "sphere", size: [.1], material: { poisson: .7 } }] }] }));
await assert.rejects(scene(0, { bodies: [{ shapes: Array(65).fill({ type: "sphere", size: [1] }) }] }));

// The contact limit of one Wasm step: 2048 boxes resting on a floor make
// 8192 contacts, the most accepted; one more box is refused.
async function boxes(count) {
    const mat = material(.5, .4, 1e7, .3, 0, 0, 0, 0, 0);
    const floor = { mass: 100, fixed: true, shapes: [{ type: "box", size: [60, 60, .1], position: [0, 0, -.1], material: mat }] };
    const list = Array.from({ length: count }, (_, i) => ({
        mass: 1, inertia: [.01, .01, .01], position: [(i % 64) * .5 - 16, Math.floor(i / 64) * .5 - 16, .0999],
        shapes: [{ type: "box", size: [.1, .1, .1], material: mat }],
    }));
    return createMulticoreSmcSystem(module, { bins: [64, 64, 1], displacement: "multistep", bodies: [floor, ...list] });
}
const most = await boxes(2048);
assert.equal(most.step(STEP).contacts, 8192);
const mib = most.memory() / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);
const over = await boxes(2049);
assert.throws(() => over.step(STEP));
// The largest body count of a system (the bodies of the SMC history),
// stepped within the memory bound; one more is refused.
const crowd = Array.from({ length: 16384 }, (_, i) => ({ position: [i, 0, 0], collide: false }));
const most16k = await createMulticoreSmcSystem(module, { bodies: crowd });
most16k.step(STEP);
const crowdMib = most16k.memory() / 2 ** 20;
assert.ok(crowdMib < 96, `${crowdMib} MiB`);
await assert.rejects(createMulticoreSmcSystem(module, { bodies: [...crowd, crowd[0]] }));
console.log(`multicore SMC step: 150 steps, largest state error ${worst[0]}, force error ${worst[1]}; roll 80 steps, ${rollWorst}; ${reports} contact reports, largest error ${worstContact}; 8192 contacts in ${mib} MiB; 16384 bodies in ${crowdMib} MiB`);
