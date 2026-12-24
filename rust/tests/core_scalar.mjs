// ChFunction reference from src/tests/rust/core-scalar.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createScalarFunctions, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const world = await createSystem(module);
const f = await createScalarFunctions(module);
const points = [[0.5, -3], [-1.5, 1], [2, 1.5], [-0.25, 2.5]];
const tables = [
    [points, false], [points, true], [[], false], [[[0.25, -3.75]], true],
    [[[1e11 - 1, 0], [1e11, 3], [1e11 + 1, 1]], false],
];
const curves = tables.map(([p, flag]) => f.interpolator(p, flag));
const poly = new Float64Array([2, -3, 1.5, 0.2, 0, -0.0625, 0.03125]);
const csv = await readFile(new URL("core-scalar.csv", import.meta.url), "utf8");
const counts = Array(14).fill(0);
for (const line of csv.trim().split("\n")) {
    const [id, x, ...expected] = line.split(",").map(Number);
    assert.equal(expected.length, 4);
    counts[id]++;
    if (id === 3 || id === 4) {
        const chrono = f.chronoPolynomial(x, id === 3 ? poly : [0, 0, 1e12, 1]);
        for (const [order, value] of expected.entries()) {
            const tolerance = order === 3 && id === 3 ? 1e-8 : 5e-13;
            assert.ok(Math.abs(chrono[order] - value) < tolerance + 8 * Number.EPSILON * Math.abs(value));
        }
    }
    let actual;
    switch (id) {
        case 0: actual = f.constant(-3.25); break;
        case 1: actual = f.ramp(x, 1.125, -2.25); break;
        case 2:
            actual = f.sine(x, -1.5, 1.75, 0.375, -0.25);
            assert.deepEqual(world.sine(x, -1.5, 1.75, 0.375, -0.25), actual);
            break;
        // Chrono's ChFunctionPoly inherits a forward difference for jerk.
        // Check that reference independently of the analytic Wasm result.
        case 3: {
            actual = f.polynomial(x, poly);
            const jerk = 1.2 + 3.75 * x * x * (x - 1);
            assert.ok(Math.abs(expected[3] - jerk) < 1e-8);
            expected[3] = jerk;
            break;
        }
        case 4:
            actual = f.polynomial(x, [0, 0, 1e12, 1]);
            assert.equal(expected[3], 0); // all three C++ stencil ordinates round alike
            expected[3] = 6;
            break;
        case 5: actual = f.poly23(x, -1.75, -0.5, 1.25); break;
        case 6: actual = f.poly345(x, 2.75, 1.75); break;
        case 7: actual = f.cycloidal(x, -1.25, 1.75); break;
        case 8: actual = f.sineStep(x, -0.5, 2.25, 1.25, -0.875); break;
        default:
            actual = curves[id - 9](x);
            assert.deepEqual(f.interpolate(x, ...tables[id - 9]), actual);
    }
    assert.equal(actual.length, 4);
    for (const [order, y] of expected.entries()) {
        assert.ok(Math.abs(actual[order] - y) < 5e-13 + 8 * Number.EPSILON * Math.abs(y), `${line} order ${order}`);
    }
}
assert.deepEqual(counts, [8, 8, 8, 8, 8, 12, 12, 12, 12, 25, 25, 3, 3, 5]);
assert.deepEqual(f.sine(0.25, 2, 1), world.sine(0.25, 2, 1));

// Callers can alternate tables after editing the source or failing to
// construct another table. Compiled closures keep independent snapshots.
const input = [[1, 3], [0, 0]];
const clamp = f.interpolator(input);
const extrapolate = f.interpolator(input, true);
input[0][1] = 7;
assert.equal(f.interpolate(2, input)[0], 7);
assert.equal(clamp(2)[0], 3);
for (const invalid of [
    () => f.constant(NaN),
    () => f.ramp(Infinity, 2, 3),
    () => f.sine(0, 1, 1, 0, -Infinity),
    () => f.polynomial(1, []),
    () => f.polynomial(1, [1, NaN]),
    () => f.polynomial(2, [0, Number.MAX_VALUE]),
    () => f.poly23(0, 1, 2, 2),
    () => f.poly345(0, 1, -1),
    () => f.cycloidal(0, 1, 0),
    () => f.sineStep(0, 2, 1, 0, 1),
    () => f.interpolate(0, [[0, 1]], 1),
    () => f.interpolator([[0], [1, 3]]),
    () => f.interpolator([[0, Infinity]]),
    () => f.interpolator([[0, 1], [1, 2], [-0, 3]]),
    () => clamp(NaN),
]) assert.throws(invalid, RangeError);
assert.equal(clamp(2)[0], 3);
assert.equal(extrapolate(2)[0], 6);
assert.equal(clamp(2)[0], 3);
