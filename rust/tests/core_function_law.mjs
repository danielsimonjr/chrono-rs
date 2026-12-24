// ChFunction getters, setters, defaults and GetType through Wasm, against
// src/tests/rust/core-function-law.sh. Mirrors rust/tests/core_function_law.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFunctionLaw, createRotationSpline, createSquad } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const XS = [-0.5, 0, 0.25, 0.5, 1, 1.5, 2.5, 3, 4];
const laws = await createFunctionLaw(module);
const rows = [];
const sample = (id, law, xs) => { for (const x of xs) rows.push([0, id, x, ...law.sample(x)]); };
const values = (id, step, v) => rows.push([1, id, step, ...v]);
const reject = (id, step, call) => {
    assert.throws(call, RangeError);
    rows.push([3, id, step]);
};
const kind = (id, law) => rows.push([2, id, laws.types.indexOf(law.getType())]);

// 1 CONSTANT
const c = laws.create("CONSTANT");
values(1, 0, [c.getConstant()]);
c.setConstant(2.5);
values(1, 1, [c.getConstant()]);
sample(1, c, [-1, 3]);

// 2 RAMP
const r = laws.create("RAMP");
values(2, 0, [r.getStartVal(), r.getAngularCoeff()]);
r.setStartVal(-1);
r.setAngularCoeff(3);
values(2, 1, [r.getStartVal(), r.getAngularCoeff()]);
sample(2, r, [-2, 0.5]);

// 3 SINE
const sineValues = s => [s.getAmplitude(), s.getFrequency(), s.getAngularRate(), s.getPhase(), s.getShift()];
const s = laws.create("SINE");
values(3, 0, sineValues(s));
sample(3, s, [0.7]);
const s2 = laws.create("SINE");
s2.setAmplitude(2);
s2.setFrequency(0.5);
s2.setPhase(0.3);
s2.setShift(1);
values(3, 1, sineValues(s2));
sample(3, s2, XS);
s2.setAngularRate(4);
values(3, 2, sineValues(s2));
s2.setFrequency(1.25);
s2.setPhase(-0.4);
s2.setShift(-2);
s2.setAmplitude(-1.5);
values(3, 3, sineValues(s2));
sample(3, s2, XS);

// 4 POLY
const p = laws.create("POLY");
values(4, 0, [p.getOrder(), p.getDegree(), p.getCoefficients()[0]]);
sample(4, p, [1]);
p.setCoefficients([1, -2, 0.5, 0.25]);
values(4, 1, [p.getOrder(), p.getDegree()]);
sample(4, p, XS);
reject(4, 2, () => p.setCoefficients([]));
values(4, 3, [p.getOrder(), p.getCoefficients()[3]]);

// 5 POLY23
const p23 = laws.create("POLY23");
values(5, 0, [p23.getAmplitude(), p23.getStart(), p23.getEnd()]);
sample(5, p23, XS);
p23.setStartArg(1);
p23.setEndArg(3);
p23.setAmplitude(-2);
values(5, 1, [p23.getAmplitude(), p23.getStart(), p23.getEnd(), p23.getPositiveAccelerationCoeff(),
    p23.getNegativeAccelerationCoeff(), p23.getVelocityCoefficient()]);
sample(5, p23, XS);

// 6 POLY345 and 7 CYCLOIDAL
const p345 = laws.create("POLY345");
values(6, 0, [p345.getHeight(), p345.getWidth()]);
p345.setWidth(2);
p345.setHeight(-3);
reject(6, 1, () => p345.setWidth(0));
reject(6, 2, () => p345.setWidth(-1));
values(6, 3, [p345.getHeight(), p345.getWidth(), p345.getPositiveAccelerationCoeff(),
    p345.getNegativeAccelerationCoeff(), p345.getVelocityCoefficient()]);
sample(6, p345, XS);
const cy = laws.create("CYCLOIDAL");
values(7, 0, [cy.getHeight(), cy.getWidth()]);
cy.setWidth(2);
cy.setHeight(-3);
reject(7, 1, () => cy.setWidth(0));
reject(7, 2, () => cy.setWidth(-1));
values(7, 3, [cy.getHeight(), cy.getWidth()]);
sample(7, cy, XS);

// 8 CONSTACC
const acc = f => [f.getDisplacement(), f.getFirstAccelerationEnd(), f.getSecondAccelerationStart(), f.getDuration()];
const ca = laws.create("CONSTACC");
values(8, 0, acc(ca));
values(8, 1, [ca.getPositiveAccelerationCoeff(), ca.getNegativeAccelerationCoeff(), ca.getVelocityCoefficient()]);
sample(8, ca, XS);
ca.setDuration(2);
ca.setFirstAccelerationEnd(0.3);
values(8, 2, acc(ca));
ca.setSecondAccelerationStart(0.2);
values(8, 3, acc(ca));
ca.setFirstAccelerationEnd(0.6);
values(8, 4, acc(ca));
ca.setAccelerationPoints(0.25, 0.75);
ca.setDisplacement(-2);
values(8, 5, acc(ca));
sample(8, ca, XS);
reject(8, 6, () => ca.setAccelerationPoints(0.8, 0.2));
reject(8, 7, () => ca.setFirstAccelerationEnd(1.5));
reject(8, 8, () => ca.setSecondAccelerationStart(-0.1));
reject(8, 9, () => ca.setDuration(-1));
reject(8, 10, () => ca.setAccelerationPoints(0.5, 1.5));
values(8, 11, acc(ca));
const ca2 = laws.create("CONSTACC");
ca2.setDisplacement(1.5);
ca2.setDuration(3);
ca2.setAccelerationPoints(0.2, 0.9);
values(8, 12, acc(ca2));
sample(8, ca2, XS);
// A zero duration: C++ accepts it against its message, the port refuses it
// by default and accepts it as compiled.
assert.throws(() => ca.setDuration(0), RangeError);
assert.equal(ca.getDuration(), 2);
ca.setDuration(0, { compiled: true });
values(8, 13, acc(ca));
assert.throws(() => ca.setDuration(-1, { compiled: true }), RangeError);

// 9 FILLET3
const fil = f => [f.getWidth(), f.getStartVal(), f.getEndVal(), f.getStartDer(), f.getEndDer()];
const fl = laws.create("FILLET3");
values(9, 0, fil(fl));
sample(9, fl, [0.5]);
fl.setWidth(2);
fl.setStartVal(1);
fl.setEndVal(3);
fl.setStartDer(0.5);
fl.setEndDer(-1);
values(9, 1, fil(fl));
sample(9, fl, XS);
fl.setup();
sample(9, fl, [-0.5, 0, 2, 2.5]);
reject(9, 2, () => fl.setWidth(-1));
values(9, 3, fil(fl));
// The cubic of the documented conditions: y(0) = 1, y(2) = 3, y'(0) = 0.5, y'(2) = -1.
const [c1, c2, c3, c4] = fl.getCubic();
for (const [a, b] of [[c4, 1], [8 * c1 + 4 * c2 + 2 * c3 + c4, 3], [c3, 0.5], [12 * c1 + 4 * c2 + c3, -1]]) {
    assert.ok(Math.abs(a - b) < 1e-14, `${a} vs ${b}`);
}
// A zero width: refused as documented, accepted as compiled.
const fz = laws.create("FILLET3");
fz.setStartVal(1);
fz.setEndVal(3);
assert.throws(() => fz.setWidth(0), RangeError);
fz.setWidth(0, { compiled: true });
assert.throws(() => fz.setWidth(-1, { compiled: true }), RangeError);
values(9, 4, [fz.getWidth(), fz.getStartVal(), fz.getEndVal()]);
fz.setup();
sample(9, fz, [-0.5, 0, 0.5]);

// 10 SINE_STEP
const ss = laws.sineStep([1, 3], [3, 1]);
sample(10, ss, XS);
ss.setFirstPoint([0, 0]);
sample(10, ss, XS);
ss.setSecondPoint([2, 5]);
sample(10, ss, XS);
assert.throws(() => ss.setSecondPoint([0, 1]), RangeError);
assert.deepEqual([ss.getFirstPoint(), ss.getSecondPoint()], [[0, 0], [2, 5]]);

// 11 CONSTJERK
const jerk = j => [j.getDuration(), j.getDisplacement(), ...j.getBoundaryConditions()];
const cj = laws.create("CONSTJERK");
values(11, 0, jerk(cj));
sample(11, cj, [0.5]);
cj.setupLimits(2, -1, 1, 2, 4);
values(11, 1, jerk(cj));
sample(11, cj, XS);

// 12 INTERP
const table = laws.create("INTERP");
sample(12, table, [0.5]);
table.addPoint(1, 2);
table.addPoint(-1, -3);
table.addPoint(0.3, 0.7);
table.addPoint(2.5, -1);
reject(12, 0, () => table.addPoint(0.3, 9));
table.addPoint(1, 0.1, true);
values(12, 1, [table.getStart(), table.getEnd(), table.getMax(), table.getMin(), table.getCount()]);
values(12, 2, table.getTable().flat());
sample(12, table, [0.2, 0.3, 1, 1.4, 1, 0.3, -1, 2.5, -2, 3]);
table.setExtrapolate(true);
assert.equal(table.getExtrapolate(), true);
sample(12, table, [-2, 3, 0.3]);
table.reset();
assert.equal(table.getCursor(), 0);
assert.ok(Number.isNaN(table.getStart()));
sample(12, table, [0.5]);
table.addPoint(0, 1);
sample(12, table, [-1, 0, 1]);
table.addPoint(2, 5);
table.addPoint(1, 0);
sample(12, table, [-1, 0.5, 1, 1.5, 3]);

// 13 LAMBDA has no Wasm form: a JavaScript closure is the law. Its rows
// are left out of this comparison; the native replay checks them.

// 14 MIRROR, 15 REPEAT and 16 OPERATOR
const poly = laws.create("POLY");
poly.setCoefficients([0.5, 1, -0.25]);
const mi = laws.create("MIRROR");
values(14, 0, [mi.getMirrorAxis()]);
sample(14, mi, [1]);
mi.setOperandFunction(poly);
mi.setMirrorAxis(1.5);
values(14, 1, [mi.getMirrorAxis()]);
sample(14, mi, XS);
const re = laws.create("REPEAT");
values(15, 0, [re.getSliceStart(), re.getSliceWidth(), re.getSliceShift()]);
sample(15, re, [1]);
re.setRepeatedFunction(poly);
re.setSliceStart(0.5);
re.setSliceWidth(1.25);
re.setSliceShift(0.3);
values(15, 1, [re.getSliceStart(), re.getSliceWidth(), re.getSliceShift()]);
sample(15, re, XS);
const op = laws.create("OPERATOR");
values(16, 0, [op.getOperationType()]);
const ramp = laws.create("RAMP");
ramp.setStartVal(1);
ramp.setAngularCoeff(2);
op.setFirstOperandFunction(poly);
op.setSecondOperandFunction(ramp);
const libm = new Set();
for (let k = 0; k <= 9; k++) {
    op.setOperationType(k);
    values(16, 1 + k, [op.getOperationType()]);
    if (k === 4) libm.add(rows.length).add(rows.length + 1);
    sample(16, op, [0.25, 1.5]);
}
assert.throws(() => op.setOperationType(10), RangeError);
assert.equal(mi.setSliceWidth, undefined);

// 17 rotation B-spline and 18 SQUAD knot maps
const q = [[1, 0, 0, 0], [0.8, 0.6, 0, 0], [0.5, 0.5, 0.5, -0.5], [-0.6, 0, 0.8, 0], [0.8, 0, 0, -0.6]];
const rb = await createRotationSpline(module, { degree: 2, rotations: q, knots: [-2, -2, -2, -1, 2, 3, 3, 3] });
values(17, 0, [rb.getOrder(), Number(rb.getClosed()), rb.rotations().length, rb.knots().length]);
for (const u of [-0.5, 0, 0.25, 1, 1.75]) values(17, 1, [u, rb.knotUFromU(u), rb.uFromKnotU(u)]);
const rs = await createSquad(module, { rotations: q, knots: [-2, -1, 0.5, 1, 4] });
values(18, 0, [Number(rs.getClosed()), rs.rotations().length, rs.knots().length]);
for (const u of [-0.5, 0, 0.25, 1, 1.75]) values(18, 1, [u, rs.knotUFromU(u), rs.uFromKnotU(u)]);
assert.equal(rs.getOrder(), 3);

// GetType of each class; the classes without a Wasm form use their C++ values.
for (const [id, law] of [[1, c], [2, r], [3, s], [4, p], [5, p23], [6, p345], [7, cy], [8, ca], [9, fl], [10, ss],
    [11, cj], [12, table]]) kind(id, law);
for (const [id, law] of [[14, mi], [15, re], [16, op]]) kind(id, law);
for (const [id, name] of [[19, "BSPLINE"], [20, "DERIVATIVE"], [21, "INTEGRAL"], [22, "SEQUENCE"]]) {
    rows.push([2, id, laws.types.indexOf(name)]);
}

// Closed-form laws agree to rounding; the table differences of case 12
// reach 4e11, so compare relative to the size of the value.
const close = (a, b) => Math.abs(a - b) <= 1e-11 * Math.max(1, Math.abs(b));
const csv = await readFile(new URL("core-function-law.csv", import.meta.url), "utf8");
const expected = csv.trim().split("\n").map(l => l.split(",").map(Number))
    .filter(e => !(e[1] === 13 && (e[0] === 0 || e[0] === 2)));
assert.equal(rows.length, expected.length);
let worst = 0;
expected.forEach((e, i) => {
    const a = rows[i];
    assert.equal(a.length, e.length, `row ${i + 1}: ${a} vs ${e}`);
    if (e[0] === 0 && e[1] === 12) assert.ok(Object.is(a[3], e[3]), `row ${i + 1}: ${a} vs ${e}`);
    a.forEach((x, k) => {
        // POW calls the libm pow, whose last bit differs between the Wasm
        // and the native library. ChFunction differences each derivative
        // with steps h = 4e-6 and weights up to 8 per level, so a few ulps
        // of the value grow to 8^n eps |y| / h^n in the n-th derivative.
        const n = k - 3;
        if (libm.has(i) && n > 0) {
            const bound = 4 * 8 ** n * 2.3e-16 * Math.max(1, Math.abs(e[3])) / 4e-6 ** n;
            assert.ok(Math.abs(x - e[k]) <= bound, `row ${i + 1}: ${a} vs ${e}`);
            return;
        }
        assert.ok(close(x, e[k]), `row ${i + 1}: ${a} vs ${e}`);
        worst = Math.max(worst, Math.abs(x - e[k]) / Math.max(1, Math.abs(e[k])));
    });
});

// Rejected calls keep the state; the registry and the value budget have limits.
assert.throws(() => laws.create("SINE_STEP"), RangeError);
assert.throws(() => laws.create("LAMBDA"), RangeError);
assert.throws(() => s.setPhase(Infinity), RangeError);
assert.equal(s.getPhase(), 0);
const big = laws.create("POLY");
big.setCoefficients(new Float64Array(999_000).fill(1));
assert.equal(big.getOrder(), 999_000);
assert.throws(() => poly.setCoefficients(new Float64Array(2_000).fill(1)), RangeError);
assert.equal(poly.getOrder(), 3);
assert.ok(laws.memoryBytes() < 96 * 1024 * 1024);
// Operators that read the previous law twice double the work at each level.
// Below the depth limit of 32 every read is finite, so 30 levels would take
// 2^30 reads per value: a sample stops at its evaluation budget instead. A
// cycle of two operators ends at the depth limit.
{
    let previous = laws.create("RAMP");
    for (let i = 0; i < 30; i++) {
        const o = laws.create("OPERATOR");
        o.setFirstOperandFunction(previous);
        o.setSecondOperandFunction(previous);
        previous = o;
    }
    const a = laws.create("OPERATOR");
    const b = laws.create("OPERATOR");
    a.setFirstOperandFunction(b);
    a.setSecondOperandFunction(b);
    b.setFirstOperandFunction(a);
    b.setSecondOperandFunction(a);
    const start = Date.now();
    assert.throws(() => previous.sample(0.5), RangeError);
    assert.throws(() => a.sample(0.5), RangeError);
    assert.ok(Date.now() - start < 5000, `${Date.now() - start} ms`);
}
let count = 0;
try {
    for (;;) { laws.create("CONSTANT"); count++; }
} catch (e) {
    assert.ok(e instanceof RangeError);
}
assert.ok(count > 0 && count < 256);
console.log(`core_function_law: ${expected.length} rows, largest scaled error ${worst.toExponential(2)}`);
