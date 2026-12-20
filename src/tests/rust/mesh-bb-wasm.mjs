// node mesh-bb-wasm.mjs /path/to/runtime [bb.csv from mesh-bb.sh]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const runtime = pathToFileURL(resolve(process.argv[2]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const world = await createSystem(await readFile(new URL("chrono_rs.wasm", runtime)));
const input = await readFile(process.argv[3] ?? "bb.csv", "utf8");
const totals = [[0, 0], [0, 0]];
const seen = new Set();
let iterationTotal = 0;
for (const line of input.trim().split(/\r?\n/)) {
    const r = line.split(",").map(x => x.trim() ? Number(x) : NaN);
    assert.ok(r.every(Number.isFinite));
    const [mu, scene, step, count, iterations] = r;
    const key = [mu, scene, step].join("/");
    assert.ok(mu === 0.5 || mu === 1 / 32);
    assert.ok(Number.isInteger(scene) && scene >= 0 && scene < 8);
    assert.ok(Number.isInteger(step) && step >= 0 && step < 256);
    assert.ok(!seen.has(key), key);
    seen.add(key);
    iterationTotal += iterations;
    assert.ok(count === 1 || count === 2);
    assert.equal(r.length, 17 + 24 * count);
    const rows = [], expected = [];
    for (let k = 11; k < r.length - 6; k += 8) {
        rows.push({ bias: r[k], jacobian: r.slice(k + 1, k + 7) });
        expected.push(r[k + 7]);
    }
    const friction = Array.from({ length: count }, () => [mu, 0, 0]);
    const result = world.solveContactRows([0.5, 0.5, 0.5, 1, 1, 1], r.slice(5, 11), rows, friction);
    assert.equal(result.iterations, iterations, key);
    expected.forEach((x, i) => assert.ok(result.impulses[i] === x, key + " impulse " + i));
    r.slice(-6).forEach((x, i) => assert.ok(result.velocity[i] === x, key + " velocity " + i));
    const total = totals[Number(mu === 0.5)];
    total[0]++;
    total[1] += count;
}
assert.equal(iterationTotal, 129956);
assert.deepEqual(totals, [[1282, 2350], [1414, 2478]]);
console.log("Wasm matched all 2,696 solves and 4,828 contacts.");
