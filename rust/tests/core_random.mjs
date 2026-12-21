// Seeded Linux libstdc++ replay from src/tests/rust/core-random.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRandom } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const csv = await readFile(new URL("core-random.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const density = [[-3, 0], [-2, 2], [-0.25, 0], [0.125, 0], [1.5, 4], [2, 1]];
const weights = [[4, 2], [-3, 3], [2.5, 0], [8, 4], [0, 1], [9, 2]];
// ChRandom and each distribution have independent state in Chrono.
const streams = await Promise.all(Array.from({ length: 8 }, () => createRandom(module)));
const [direct, fixed, uniform, normal, weibull, zhang, a, b] = streams;
const continuum = a.continuum(density), discrete = b.discrete(weights);
assert.deepEqual([...discrete.x], weights.map(([x]) => x));
let index = 0;
for (const seed of [0, 5489, 0x9e3779b9, 0xffffffff]) {
    for (const stream of streams) stream.reseed(seed);
    for (let i = 0; i <= 1024; ++i) {
        const actual = [
            seed, i, direct.get(), fixed.constant(-3.5), uniform.uniform(-2.25, 5.75),
            normal.normal(-1.25, 2.5), weibull.weibull(1.75, 3), zhang.zhang(3.25, 1),
            continuum.sample(), discrete.sample(),
            continuum.x[i % 6], continuum.cdf[i % 6], discrete.cdf[i % 6],
        ];
        if (rows[index]?.[0] !== seed || rows[index][1] !== i) continue;
        const row = rows[index++];
        assert.equal(row.length, actual.length);
        actual.forEach((value, j) => {
            if (j >= 5 && j <= 7) {
                assert.ok(Math.abs(value - row[j]) <= 3e-14 * Math.max(1, Math.abs(row[j])),
                    `seed ${seed}, ordinal ${i}, field ${j}: ${value} vs ${row[j]}`);
            } else {
                assert.equal(value, row[j]);
            }
        });
    }
}
assert.equal(index, 84);
assert.equal(index, rows.length);

const rng = await createRandom(module);
const first = rng.normal(), second = rng.normal();
rng.reseed(5489);
assert.equal(rng.normal(), first);
const reference = rng.get();
rng.reseed(5489); // drops the spare normal
assert.equal(rng.normal(), first);
assert.equal(rng.get(), reference);
assert.equal(rng.normal(3, 2), 2 * second + 3);

const points = [[7, 1], [-3, 0], [9, 3]];
const d = rng.discrete(points);
assert.deepEqual([...d.cdf], [0.25, 0.25, 1]);
points[0][0] = -4;
d.x.fill(-1);
d.cdf.fill(-1);
const c = rng.continuum([[0, 0], [1, 0], [2, 4], [3, 0], [4, 0]]);
assert.deepEqual([...c.x], [0.5, 1.5, 2.5, 3.5, 4]);
assert.deepEqual([...c.cdf], [0, 0.5, 1, 1, 1]);
assert.equal(d.quantile(0), 0);
assert.equal(d.quantile(0.25), 7);
assert.equal(c.quantile(0.25), 1);
assert.equal(d.quantile(0.25 + Number.EPSILON), 9);
assert.equal(c.quantile(1), 2.5);
assert.equal(c.quantile(0), 0);

for (const seed of [-1, 1.5, 2 ** 32, NaN, null]) {
    await assert.rejects(createRandom(module, seed), RangeError);
}
rng.reseed(0);
for (const invalid of [
    () => rng.reseed(-1), () => rng.constant(NaN), () => rng.uniform(2, 1),
    () => rng.normal(1, 0), () => rng.weibull(1, 0), () => rng.zhang(1, 1),
    () => rng.discrete([]), () => rng.discrete([[1, -1]]), () => rng.discrete([[0]]),
    () => rng.continuum([[1, 2]]), () => rng.continuum([[1, 0], [2, 0]]),
    () => rng.continuum([[1, 1], [1, 2]]), () => d.quantile(-1), () => c.quantile(NaN),
]) assert.throws(invalid, RangeError);
assert.equal(rng.constant(2), 2);
assert.equal(rng.get(), rows[0][2]);
assert.equal(d.sample(), d.quantile(rows[1][2]));
assert.equal(c.sample(), c.quantile(rows[2][2]));
