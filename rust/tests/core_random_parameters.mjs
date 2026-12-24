// Public getter and fractional seed checks from src/tests/rust/core-random-parameters.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRandom } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("core-random-parameters.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(s => s.split(",").map(Number));
const rng = await createRandom(module);
const settings = [
    [0.875, 0, 1, 1, 1, 3.25, 1],
    [1.75, -1.25, 2.5, 1.75, 3, 2.25, 0.3],
    [5489.125, 8, 0.25, 0.5, 17.5, 1.7, 0.125],
    [4294967295.75, -32, 1e-5, 12, 0.01, 1.25e-8, 0],
];
let row = 0;
for (const [index,[seed,mean,dev,shape,scale,avg,min]] of settings.entries()) {
    rng.setSeed(seed);
    const n = rng.normalDistribution(mean, dev);
    const w = rng.weibullDistribution(shape, scale);
    const z = rng.zhangDistribution(avg, min);
    const k = index + 1;
    const density = [[-3,0],[-2,2],[-0.25,0],[0.125,0],[1.5,3*k],[2,1]];
    const weights = [[4,2],[-3,3],[2.5,0],[4,4],[0,1],[9,2*k]];
    const c = rng.continuum(density), d = rng.discrete(weights);
    for (const pair of [...density, ...weights]) pair.fill(0);
    c.points()[0].fill(123);
    for (let i = 0; i < 6; ++i) {
        assert.deepEqual([index, seed, i, rng.get(), n.mean, n.stdDev, w.shape, w.scale,
            z.average, z.minimum, ...c.points()[i], c.x[i], c.cdf[i], ...d.points()[i], d.cdf[i]], rows[row++]);
    }
    const direct = await createRandom(module, Math.trunc(seed));
    rng.setSeed(seed);
    assert.equal(n.sample(), direct.normal(mean, dev));
    assert.equal(w.sample(), direct.weibull(shape, scale));
    assert.equal(z.sample(), direct.zhang(avg, min));
    assert.equal(n.sample(), direct.normal(mean, dev));
}
assert.equal(row, rows.length);

rng.reseed(12);
const standard = rng.normalDistribution();
assert.throws(() => { standard.mean = 2; }, TypeError);
const first = standard.sample();
const expected = await createRandom(module, 12);
assert.equal(expected.normal(), first);
for (const seed of [-0.1, 4294967296, Infinity, NaN, "1"])
    assert.throws(() => rng.setSeed(seed), RangeError);
for (const invalid of [() => rng.normalDistribution(2,0), () => rng.weibullDistribution(1,NaN),
    () => rng.zhangDistribution(3,3)]) assert.throws(invalid, RangeError);
assert.equal(standard.sample(), expected.normal());
assert.equal(rng.get(), expected.get());
standard.sample();
rng.setSeed(12.99);
assert.equal(standard.sample(), first);
