import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createQuadrature } from "../web/chrono.mjs";

const q = await createQuadrature(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-quadrature.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n");
assert.equal(rows.length, 46);
const x = [-0.5, 1.5], y = [1, 0.25], z = [0.5, 2];
const f = (u, v) => Math.exp(u - 2 * v) + u * v;
const g = (u, v, w) => Math.cos(2 * u + v - w) + u * v * w;
const integrals = [
    n => q.integrate1D(n, ...x, t => Math.cos(t) + t * t * t),
    n => q.integrate2D(n, x, y, f),
    n => q.integrate3D(n, x, y, z, g),
    n => q.triangle(n, f),
    n => q.tetrahedron(n, g)
];
for (const row of rows) {
    const [domain, n, expected] = row.split(",").map(Number);
    const actual = integrals[domain - 1](n);
    assert.ok(Math.abs(actual - expected) < (n > 10 ? 2e-11 : 1e-12), row);
}
const nested = q.integrate1D(64, 0, 1, t => q.triangle(2, (u, v) => t * (u + v)));
assert.ok(Math.abs(nested - 1 / 6) < 1e-13);
for (const n of [0, 1.5, 65, 2 ** 32 + 2]) assert.throws(() => integrals[0](n));
assert.throws(() => q.triangle(6, f));
assert.throws(() => q.tetrahedron(4, () => NaN));
assert.throws(() => q.integrate2D(3, [0], y, f));
assert.throws(() => q.integrate1D(1, 0, Infinity, () => 1));

const reports = (await readFile(new URL("core-quadrature-report.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => String.fromCharCode(...line.split(",").map(Number)));
assert.deepEqual([q.printTables(), q.printTables(4,7), q.printTables(12,16)], reports);
assert.throws(() => q.printTables(7,5));
assert.throws(() => q.printTables(0,3));
assert.throws(() => q.printTables(1,65));
