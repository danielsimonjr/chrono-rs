// Replays solver-refine-ladder.csv (singular ladders of four-bar cells) through solveRefine with the tolerances of
// solver_refine_ladder.rs, then the refused inputs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { solveRefine } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(process.argv[3] ?? new URL("solver-refine-ladder.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 12);

// The ladder of solver-refine-ladder.sh: inverse masses, free velocities and rows.
function ladder(cells, ratio) {
    const centers = [], inverse = [];
    for (let c = 0; c < cells; c++) {
        for (const [x, m] of [[[0, c + 0.5, 0], 1], [[2, c + 0.5, 0], 1], [[1, c + 1, 0], ratio]]) {
            centers.push(x);
            inverse.push(1 / m, 1 / m, 1 / m, 1 / (m / 12), 1 / (m / 12), 1 / (m / 6));
        }
    }
    const rows = [];
    const pin = (a, b, p) => {
        for (let k = 0; k < 5; k++) {
            const jacobian = [];
            for (const [body, sign] of [[a, 1], [b, -1]]) {
                if (body === null) continue;
                const x = centers[body];
                const q = [p[0] - x[0], p[1] - x[1], p[2] - x[2]];
                jacobian.push([6 * body + k, sign]);
                if (k < 3) {
                    const w = [[0, q[2], -q[1]], [-q[2], 0, q[0]], [q[1], -q[0], 0]][k];
                    w.forEach((v, j) => { if (v !== 0) jacobian.push([6 * body + 3 + j, sign * v]); });
                }
            }
            rows.push({ jacobian });
        }
    };
    for (let c = 0; c < cells; c++) {
        const below = c === 0 ? null : 3 * (c - 1) + 2;
        pin(below, 3 * c, [0, c, 0]);
        pin(below, 3 * c + 1, [2, c, 0]);
        pin(3 * c, 3 * c + 2, [0, c + 1, 0]);
        pin(3 * c + 1, 3 * c + 2, [2, c + 1, 0]);
    }
    const free = inverse.map((_, i) => Math.sin(1.7 * i));
    return { inverse, free, rows };
}

const residual = (rows, v) => Math.max(...rows.map(r => Math.abs(r.jacobian.reduce((s, [k, j]) => s + j * v[k], 0) + (r.bias ?? 0))));

for (let g = 0; g < 12; g += 3) {
    const group = table.slice(g, g + 3);
    const [cells, ratio] = group[0];
    const { inverse, free, rows } = ladder(cells, ratio);
    assert.equal(rows.length, group[0][3]);
    assert.equal(group[1][4], 0);
    const best = group.filter(c => c[4] === 1).sort((a, b) => a[5] - b[5])[0];
    const { velocity, lambda } = await solveRefine(module, inverse, free, rows, { tolerance: 1e-10 });
    // The floor of solver_refine_ladder.rs: the rounding error of the impulses that hold the heavy rung.
    const largest = Math.max(...Array.from(lambda, Math.abs));
    const tolerance = 16 * Number.EPSILON * largest + 1e-12;
    const error = Math.max(...Array.from(velocity, (x, i) => Math.abs(x - best[6 + i])));
    const ours = residual(rows, velocity);
    console.log(`${cells} cells, ratio ${ratio}: residual ${ours.toExponential(3)}, C++ ${best[5].toExponential(3)}, velocity error ${error.toExponential(3)}`);
    assert.ok(error <= tolerance, `${cells} ${ratio}: ${error}`);
    assert.ok(ours <= Math.max(best[5], 1e-10, tolerance));
}

// Rows that contradict each other and too many rows are refused; the input rows stay unchanged.
{
    const { inverse, free, rows } = ladder(3, 1e5);
    rows.push({ jacobian: rows[0].jacobian, bias: 1e-3, lambda: 0.25 });
    const before = JSON.stringify(rows);
    await assert.rejects(solveRefine(module, inverse, free, rows), /No consistent active set/);
    assert.equal(JSON.stringify(rows), before);
    const big = ladder(26, 1);
    const result = await solveRefine(module, big.inverse, big.free, big.rows.slice(0, 512), { tolerance: 1e-9 });
    assert.equal(result.lambda.length, 512);
    await assert.rejects(solveRefine(module, big.inverse, big.free, big.rows.slice(0, 513)), /Invalid Chrono input/);
    for (const tolerance of [-1, NaN, Infinity]) {
        await assert.rejects(solveRefine(module, inverse, free, rows.slice(0, 20), { tolerance }), /Invalid Chrono input/);
    }
    await assert.rejects(solveRefine(module, inverse, free, rows.slice(0, 20), { maxIterations: 3 }), /Invalid Chrono input/);
}
console.log("solver_refine_ladder.mjs passed");
