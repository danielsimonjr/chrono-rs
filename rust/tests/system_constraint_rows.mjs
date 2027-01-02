// The constraint rows of every joint against the links of a compiled ChSystem: rust/tests/system-constraint-rows.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("system-constraint-rows.csv", import.meta.url), "utf8");
const records = text.trim().split("\n").map(line => {
    const r = line.split(",").map(Number), n = r[3];
    assert.equal(r.length, 32 + 21 * n);
    const part = k => r.slice(32 + k * n, 32 + (k + 1) * n);
    return { scene: r[0], stage: r[1], time: r[2], counts: r.slice(3, 6), x: r.slice(6, 20), v: r.slice(20, 32),
        c: part(0), ct: part(1), cq: Array.from({ length: n }, (_, i) => r.slice(32 + 2 * n + 12 * i, 44 + 2 * n + 12 * i)),
        rest: Array.from({ length: 7 }, (_, k) => part(14 + k)) };
});
assert.equal(records.length, 72);

const product = ([a, b, c, d], [e, f, g, h]) =>
    [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const rotate = (q, v) => product(product(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const point = [0.5, 0.25, -0.125];
const rotation = product([Math.cos(0.2), Math.sin(0.2), 0, 0], [Math.cos(-0.15), 0, Math.sin(-0.15), 0]);
const [x, y, z] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(e => rotate(rotation, e));
const ball = point.map((p, i) => p + 0.4 * x[i]);
const ramp = (intercept, slope) => ({ kind: "ramp", intercept, slope });
const still = { kind: "constant", value: 0 };
const frame = { position: point, rotation };
const distance = mode => s => s.addDistanceLink(0, 1, [0.25, -0.125, 0.375], [0.75, 0.25, 0],
    { relative: true, length: 1.5, mode });
const scenes = [
    distance("rod"), distance("max"), distance("min"),
    s => s.addLockSpherical(0, 1, point), s => s.addLockSpherical(0, 1, point),
    s => s.addLockRevolute(0, 1, point, rotation),
    s => s.addWeld(0, 1, point), s => s.addWeld(0, 1, point),
    s => s.addPrismatic(0, 1, point, z),
    s => s.setPrismaticLimits(s.addPrismatic(0, 1, point, z), { min: -0.01, max: 0.02 }),
    s => s.addScrew(0, 1, point, z, 0.25),
    s => s.addCylindrical(0, 1, point, z),
    s => s.addPlanar(0, 1, point, z),
    s => s.addPointLine(0, 1, point, x),
    s => s.addPointPlane(0, 1, point, z),
    s => s.addRevolutePrismatic(0, 1, point, x, z),
    s => s.addRevoluteSpherical(0, 1, point, z, ball),
    s => s.addRevoluteTranslational(0, 1, { pivot: point, axis: z, point: ball, directionX: x, directionY: y, distance: 0.4 }),
    s => s.addUniversal(0, 1, point, x, y),
    s => s.addLinActuator(0, 1, point, [1, 0.75, 0.25], ramp(0.1, 0.5), 0.75),
    s => s.addMotionImposed(0, 1, frame, frame, [ramp(0.02, 0.1), ramp(0, -0.2), ramp(0.01, 0.3)], [still, still, still]),
    s => s.addRotationSpeedMotor(0, 1, frame, { speed: 2, offset: 0.1 }),
    s => { s.addPrismatic(0, 1, point, z); s.addLinearPositionMotor(0, 1, point, z, ramp(0.02, 0.5)); },
    s => { distance("max")(s); s.addLockRevolute(0, 1, point, rotation); s.addLockSpherical(0, 1, point);
        s.addUniversal(0, 1, point, x, y); },
];

// How the rows of a scene follow from the compiled ones, as groups [kind, number of rows]. "same": equal. "universal": the
// point rows have the opposite sign. "basis": the same constraint in another basis, so a regular matrix maps the compiled Cq,
// C and Ct to these. The markers of addWeld and addLockSpherical have world axes, those of the generator the axes of the frame.
// "other": the compiled rotation rows hold half the sine of the angle and not the angle (screw, cylindrical, planar and
// revolute-prismatic), or the force of the prismatic joint is at the mass center; these are "basis" at the first stage only.
function groups({ scene, stage, counts: [n] }) {
    const first = k => (stage ? [["basis", k], ["other", n - k]] : [["basis", n]]);
    switch (scene) {
    case 3: case 4: case 6: case 7: case 13: return [["basis", n]];
    case 8: case 22: return first(0);
    // The recovery speed is set in this scene, so all stages agree. The last rows are the two limits.
    case 9: return [["basis", 5], ["same", n - 5]];
    case 10: case 11: case 15: return first(2);
    case 12: return first(1);
    case 18: return [["universal", 4]];
    case 23: return [["same", 6], ["basis", 3], ["universal", 4]];
    default: return [["same", n]];
    }
}

// Bound of the error relative to 1 + |value|; the largest measured one is printed at the end.
const TOLERANCE = 1e-14;
let samples = 0, worst = 0;
function near(label, values, expected) {
    assert.equal(values.length, expected.length, label);
    values.forEach((v, i) => {
        const error = Math.abs(v - expected[i]) / (1 + Math.abs(expected[i]));
        assert.ok(error < TOLERANCE, `${label}: ${v} instead of ${expected[i]}`);
        worst = Math.max(worst, error);
        samples++;
    });
}

const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
// The matrix T with T a = b in the least squares sense, for rows a of full rank.
function transformation(a, b) {
    const n = a.length, m = a.map(r => [...a, ...b].map(c => dot(r, c)));
    for (let k = 0; k < n; k++) {
        let best = k;
        for (let i = k; i < n; i++) if (Math.abs(m[i][k]) > Math.abs(m[best][k])) best = i;
        [m[k], m[best]] = [m[best], m[k]];
        assert.ok(Math.abs(m[k][k]) > 1e-3, "dependent rows");
        const pivot = m[k].map(v => v / m[k][k]);
        m.forEach((row, i) => { m[i] = i === k ? pivot : row.map((v, j) => v - row[k] * pivot[j]); });
    }
    return b.map((_, j) => m.map(row => row[n + j]));
}
const dense = ({ jacobian }) => {
    const row = Array(12).fill(0);
    for (const [j, a] of jacobian) row[j] += a;
    return row;
};

const s = await createSystem(module);
const d = s.descriptor();
let mapped = 0, equal = 0;
for (const r of records) {
    const label = `scene ${r.scene} stage ${r.stage}`, [n, bilateral, unilateral] = r.counts;
    if (r.stage === 0) {
        s.reset();
        s.setMaxPenetrationRecoverySpeed(r.scene === 9 ? 0.6 : null);
        // The compiled plane row of ChLinkRevoluteSpherical.
        s.setCompiledQuirks({ revoluteSphericalJacobian: true });
        for (let i = 0; i < 2; i++) s.addBody({ mass: 1.25 + i, inertia: [0.75 + i, 1.5 + i, 2.25 + i] });
        s.stateScatter(r.x, r.v, r.time);
        scenes[r.scene](s);
    }
    s.stateScatter(r.x, r.v, r.time);
    assert.deepEqual(s.numConstraints(), { all: n, bilateral, unilateral }, label);
    const rows = s.loadConstraintJacobians();
    assert.equal(rows.filter(row => row.mode !== undefined).length, r.scene < 3 || r.scene === 23 ? 1 : 0);
    const own = rows.map(dense), sign = Array(n).fill(1);
    let start = 0, exact = true;
    for (const [kind, count] of groups(r)) {
        const range = Array.from({ length: count }, (_, i) => start + i);
        start += count;
        if (kind === "same" || kind === "universal") {
            if (kind === "universal") range.slice(0, 3).forEach(i => { sign[i] = -1; });
            for (const i of range) {
                near(`${label} Cq ${i}`, own[i], r.cq[i].map(a => sign[i] * a));
                near(`${label} C ${i}`, [rows[i].gap, rows[i].rate], [sign[i] * r.c[i], sign[i] * r.ct[i]]);
            }
            continue;
        }
        exact = false;
        if (kind === "other" || !count) continue;
        const compiled = range.map(i => r.cq[i]), mine = range.map(i => own[i]);
        const map = transformation(compiled, mine);
        transformation(mine, compiled);
        range.forEach((i, k) => {
            near(`${label} Cq ${i}`, own[i], own[i].map((_, j) => dot(map[k], compiled.map(row => row[j]))));
            near(`${label} C ${i}`, [rows[i].gap, rows[i].rate],
                [r.c, r.ct].map(c => dot(map[k], range.map(q => c[q]))));
            mapped++;
        });
    }
    assert.equal(start, n);
    if (r.scene === 23) assert.deepEqual(rows.map(row => row.joint), [0, 1, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3]);

    // The vectors follow from the rows; for the scenes with equal rows they are also the compiled ones.
    const zero = Array(n).fill(0), l = r.rest[2];
    const clamp = (row, both) => Math.max(-0.05, row.unilateral && !both ? 0.75 * row.gap : Math.min(0.05, 0.75 * row.gap));
    const vector = (name, values, mine, compiled) => {
        near(`${label} ${name} of the rows`, values, mine);
        if (exact) near(`${label} ${name}`, values, compiled.map((v, i) => sign[i] * v));
    };
    vector("clamped C", s.loadConstraintC(zero, 0.75, 0.05), rows.map(row => clamp(row, false)), r.rest[0]);
    vector("Ct", s.loadConstraintCt(zero, 2), rows.map(row => 2 * row.rate), r.rest[1]);
    near(`${label} Cq' L`, s.loadResidualCqL(Array(12).fill(0), l, 1), own[0].map((_, j) => dot(l, own.map(q => q[j]))));

    d.intToDescriptor(0, r.v, Array(12).fill(0), 0, l, zero);
    assert.equal(d.activeConstraints, n);
    d.constraintsBiLoadC(0.75, 0.05);
    const biases = rows.map(row => clamp(row, row.mode !== undefined));
    vector("bias of C", d.biases(), biases, r.rest[4]);
    d.constraintsBiLoadCt(2);
    vector("bias of Ct", d.biases(), rows.map((row, i) => biases[i] + 2 * row.rate), r.rest[5]);
    const back = d.intFromDescriptor(0, Array(12).fill(0), 0, zero);
    near(`${label} v`, Array.from(back.v), r.v);
    assert.deepEqual(Array.from(back.multipliers), l);
    s.stateScatterReactions(l);
    assert.deepEqual(Array.from(s.stateGatherReactions()), l);
    assert.deepEqual(r.rest[3], l);
    d.constraintsFetchReactions(0.5);
    assert.deepEqual(Array.from(s.stateGatherReactions()), l.map(v => 0.5 * v));
    equal += exact ? 1 : 0;
    d.constraintsBiReset();
    assert.deepEqual(Array.from(d.biases()), zero);

    // Rejected input changes nothing.
    for (const bad of [[...l, 0], l.slice(1), l.map(() => NaN)]) {
        assert.throws(() => s.stateScatterReactions(bad), RangeError);
        assert.throws(() => s.loadConstraintCt(bad, 1), RangeError);
    }
    assert.throws(() => d.constraintsBiLoadCt(Infinity), RangeError);
    assert.deepEqual(Array.from(s.stateGatherReactions()), l.map(v => 0.5 * v));

    // Before #430 the C++ gather skipped the lower and upper stops of scene 9.
    const historical = values => values.map((v, i) => r.scene === 9 && i >= 5 ? 0 : v);
    s.setCompiledQuirks({ revoluteSphericalJacobian: true, gatheredMultipliers: true });
    s.stateScatterReactions(l);
    assert.deepEqual(Array.from(s.stateGatherReactions()), historical(r.rest[3]));
    d.constraintsFetchReactions(0.5);
    assert.deepEqual(Array.from(s.stateGatherReactions()), historical(r.rest[6]));
    s.setCompiledQuirks({ revoluteSphericalJacobian: true });
}
// The tiny angle offset must survive a large Ct, including at HHT scales.
for (const speed of [0, 1024, -1024]) {
    const offset = 2 ** -46, scale = 2 ** 30;
    s.reset();
    for (let i = 0; i < 2; i++) s.addBody({ mass: 1 });
    s.addRotationSpeedMotor(0, 1, { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, { speed, offset });
    assert.equal(s.loadConstraintC(Array(6).fill(0), scale)[5], -offset * scale / 2);
    assert.ok(s.loadConstraintCt(Array(6).fill(0), 1)[5] === -speed / 2);
}
// A translation of 2^-46 m also survives a large positive or negative Ct.
for (const speed of [0, 1024, -1024]) {
    const offset = 2 ** -46, scale = 2 ** 30;
    s.reset();
    for (let i = 0; i < 2; i++) s.addBody({ mass: 1 });
    const origin = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
    s.addMotionImposed(0, 1, origin, origin, [still, still, ramp(offset, speed)], [still, still, still]);
    assert.equal(s.loadConstraintC(Array(6).fill(0), scale)[2], -offset * scale);
    assert.ok(s.loadConstraintCt(Array(6).fill(0), 1)[2] === -speed);
}
console.log(`system-constraint-rows.csv: ${samples} samples of ${records.length} records (${equal} with equal rows, ` +
    `${mapped} rows in another basis), largest error ${worst}`);
