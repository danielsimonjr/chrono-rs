// C++ HHT/GMRES participant with rejected windows, see coupling-buoyancy.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createInterfaceMap, createSphereDrop } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("coupling-implicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
let row = 0, peak = 0;
const sum = a => a.reduce((total, x) => total + x, 0);

for (const [id, options] of [
    { height: 0.124, velocity: -0.75, windowSize: 1 / 256, solidStep: 3 / 2048 },
    { height: 0.025, velocity: 1.5, windowSize: 7 / 1024, solidStep: 5 / 1024 },
].entries()) {
    const model = await createSphereDrop(wasm, { ...options, windows: 16 });
    const settings = id === 0 ? { fluidStep: 5 / 2048 } : { fluidStep: 1 / 512, relaxation: 0.75 };
    for (let window = 1; window <= 16; ++window) {
        const start = model.state();
        if (window === 2) {
            const failed = model.trialImplicit({ ...settings, maxIterations: 1 });
            assert.equal(failed.converged, false);
            assert.equal(failed.iterations.length, 1);
            assert.throws(() => model.accept(), RangeError);
            assert.deepEqual(model.state(), start);
        }
        const trace = model.trialImplicit(settings);
        assert.equal(trace.converged, true);
        assert.deepEqual(model.state(), start);
        assert.throws(() => model.trialImplicit(settings), RangeError);
        const { solidSteps, fluidSteps, iterations } = trace;
        assert.equal(sum(solidSteps), options.windowSize);
        assert.equal(sum(fluidSteps), options.windowSize);
        for (const [i, { exchange, response, residual }] of iterations.entries()) {
            const { end } = exchange;
            assert.deepEqual(exchange.start, start);
            assert.equal(exchange.substeps, solidSteps.length);
            assert.equal(exchange.solidImpulse, -exchange.fluidImpulse);
            assert.deepEqual(response, model.sample(end.height, end.velocity));
            assert.equal(response.force - exchange.force, residual);
            const accepted = i + 1 === iterations.length;
            assert.equal(Math.abs(residual) <= 1e-7, accepted);
            const actual = [id, window, i + 1, Number(accepted),
                solidSteps.length, solidSteps.at(-1), fluidSteps.length, fluidSteps.at(-1),
                start.time, end.time, start.time + sum(fluidSteps),
                start.height, start.velocity, start.acceleration, exchange.force,
                end.height, end.velocity, end.acceleration, response.force, residual];
            const expected = rows[row++];
            assert.equal(expected.length, actual.length);
            actual.forEach((value, j) => {
                const delta = Math.abs(value - expected[j]);
                peak = Math.max(peak, delta);
                assert.ok(delta < 1e-11, `row ${row} component ${j} ${value} vs ${expected[j]}`);
            });
        }
        if (window === 2) {
            model.reject();
            assert.deepEqual(model.state(), start);
            assert.deepEqual(model.trialImplicit(settings), trace);
        }
        assert.deepEqual(model.accept(), iterations.at(-1).exchange);
        assert.deepEqual(model.state(), iterations.at(-1).exchange.end);
    }
    assert.throws(() => model.trialImplicit(), RangeError);
}
assert.equal(row, 270);
assert.equal(rows.length, row);
const drop = await createSphereDrop(wasm);
for (const bad of [null, { fluidStep: 0 }, { fluidStep: 0.011 }, { relaxation: 1.1 },
    { tolerance: -1 }, { tolerance: NaN }, { maxIterations: 1.2 }, { maxIterations: 1001 }, { dt: 1 }]) {
    assert.throws(() => drop.trialImplicit(bad), RangeError);
}
assert.ok(drop.trialImplicit().converged);
drop.reject();

const solid = [[0, 0, 0], [0, 0, 1], [1, 0, 0]];
const fluid = [[0, 0, 1.01], [0.5, 0, 0], [0, 0, 2], [0.1, 1, 0]];
const map = await createInterfaceMap(wasm, solid, fluid);
assert.deepEqual(map.indices, [1, 0, 1, 0]);
const velocity = [[2, 3, -4], [1, 5, 7], [8, 8, 8]];
const forces = [[1, 0, 4], [2, 3, 4], [-1, 2, -3], [4, 1, 1]];
assert.deepEqual(map.consistent(velocity), [velocity[1], velocity[0], velocity[1], velocity[0]]);
assert.deepEqual(map.conservative(forces), [[6, 4, 5], [0, 2, 1], [0, 0, 0]]);
const power = (a, b) => sum(a.flat().map((x, i) => x * b.flat()[i]));
assert.equal(power(map.consistent(velocity), forces), power(velocity, map.conservative(forces)));
assert.throws(() => map.conservative(velocity), RangeError);
assert.throws(() => map.consistent([[0, NaN, 0], ...velocity.slice(1)]), RangeError);
assert.throws(() => map.conservative(forces.map(() => [0, 1e308, 0])), RangeError);
await assert.rejects(createInterfaceMap(wasm, [], fluid), RangeError);
await assert.rejects(createInterfaceMap(wasm, solid, [[0, 0, Infinity]]), RangeError);
console.log(`Implicit sphere-drop replay, ${row} trials, maximum absolute error ${peak}`);

const points = await createInterfaceMap(wasm, [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]],
    [[1.1, 0, 0], [0, 0, 0.8], [0, -0.1, 0], [1, 0.1, 0], [0, 1.1, 0], [0.1, 0, 1]]);
assert.deepEqual(points.indices, [1, 3, 0, 1, 2, 3]);
const mappedCsv = await readFile(process.argv[4] ?? new URL("coupling-map.csv", import.meta.url), "utf8");
const poses = mappedCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(poses.length, 4);
for (const [pose, data] of poses.entries()) {
    assert.equal(data.length, 88);
    assert.equal(data[0], pose);
    const triples = (start, stride, length) => Array.from({ length }, (_, i) =>
        data.slice(start + i * stride, start + i * stride + 3));
    const positions = triples(4, 6, 4);
    const speeds = triples(7, 6, 4);
    const loads = triples(34, 9, 6);
    assert.deepEqual(points.consistent(positions), triples(28, 9, 6));
    assert.deepEqual(points.consistent(speeds), triples(31, 9, 6));
    const { force, moment } = points.resultant(loads, positions, data.slice(1, 4));
    [...force, ...moment].forEach((v, i) => assert.ok(Math.abs(v - data[82 + i]) < 1e-12));
    const workRate = power([force, moment], [[0.125, -1, 2], [1, 0.5, -2]]);
    assert.ok(Math.abs(workRate - power(loads, points.consistent(speeds))) < 1e-12);
    assert.throws(() => points.resultant(loads, [], [0, 0, 0]), RangeError);
}
