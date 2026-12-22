// STEPCAF placements and BRepGProp properties from cascade-step.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseStep, tessellateStep } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("../../data/cascade/assembly.stp", import.meta.url), "utf8");
const rows = (await readFile(new URL("cascade-step.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const shapes = await parseStep(wasm, text);
assert.deepEqual(shapes.map(s => [s.path, s.parent]), [
    ["Assem1", null], ["Assem1/body1", 0], ["Assem1/body2", 0]
]);
const mm = await parseStep(wasm, text.replace("SI_UNIT( $, .METRE. )", "SI_UNIT( .MILLI., .METRE. )"));
const near = (a, b, tolerance = 1e-14) => assert.ok(Math.abs(a - b) < tolerance, a + " vs " + b);
for (const [i, s] of shapes.entries()) {
    const [w, x, y, z] = s.rotation;
    const [a, b, c] = s.position;
    const matrix = [
        1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y), a,
        2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x), b,
        2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y), c
    ];
    matrix.forEach((v, k) => near(v, rows[i][k]));
    for (const offset of [12, 16]) {
        near(s.volume, rows[i][offset], 2e-16);
        s.center.forEach((v, k) => near(v, rows[i][offset + 1 + k], 2e-12));
    }
    near(s.volume, mm[i].volume * 1e9, 1e-16);
    s.center.forEach((v, k) => near(v, mm[i].center[k] * 1e3));
}
for (const bad of [null, "", "x".repeat(2097153), text + "junk", text.replace("#1 =", "#2 ="),
                   text.replace("#108, #48", "#108, #43"), text.replace("TOROIDAL_SURFACE(", "B_SPLINE_SURFACE(")]) {
    await assert.rejects(parseStep(wasm, bad));
}

const inertia = (await readFile(new URL("cascade-inertia.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const bodies = await parseStep(wasm, text, { density: 1000 });
assert.equal(bodies.length, inertia.length);
for (const [i, s] of bodies.entries()) {
    assert.equal(inertia[i].length, 65);
    assert.equal(inertia[i][0], 1000);
    assert.ok(!("mass" in shapes[i]));
    assert.equal(s.mass, s.volume * 1000);
    for (const [j, [center, tensor]] of [[s.center, s.inertia], [s.localCenter, s.localInertia]].entries()) {
        for (const mode of [0, 1]) {
            const start = 1 + j * 32 + mode * 16;
            near(s.mass, inertia[i][start], 1e-13);
            const measured = [...center, ...tensor.flat(), ...s.principalMoments];
            assert.equal(measured.length, 15);
            measured.forEach((x, k) => near(x, inertia[i][start + 1 + k], mode ? 3e-13 : 1e-15));
        }
    }
    const axes = s.principalAxes;
    s.inertia.forEach((row, j) => row.forEach((x, k) => {
        near(x, s.principalMoments.reduce((sum, m, l) => sum + axes[j][l] * m * axes[k][l], 0), 1e-15);
    }));
}
for (const density of [NaN, Infinity, -1, 0, Number.MIN_VALUE]) {
    await assert.rejects(parseStep(wasm, text, { density }), RangeError);
}

// Project the triangles along Y and compare every hit with the original
// OCCT surface intersections, including empty bores and the torus blend.
function intersections({ positions: p, indices }, x, z) {
    const hits = [];
    for (let i = 0; i < indices.length; i += 3) {
        const a = 3 * indices[i], b = 3 * indices[i + 1], c = 3 * indices[i + 2];
        const bx = p[b] - p[a], bz = p[b + 2] - p[a + 2];
        const cx = p[c] - p[a], cz = p[c + 2] - p[a + 2];
        const denominator = bx * cz - bz * cx;
        if (Math.abs(denominator) < 1e-18) continue;
        const dx = x - p[a], dz = z - p[a + 2];
        const u = (dx * cz - dz * cx) / denominator;
        const v = (bx * dz - bz * dx) / denominator;
        if (u >= 0 && v >= 0 && u + v <= 1) hits.push((1-u-v) * p[a+1] + u * p[b+1] + v * p[c+1]);
    }
    return hits.sort((a, b) => a - b);
}

const rays = (await readFile(new URL("cascade-tessellation.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rays.length, 11);
for (const index of [1, 2]) {
    const m = await tessellateStep(wasm, text, index, { deflection: 1e-5 });
    assert.ok(m.closed && m.signedVolume > 0);
    assert.ok(m.normals.every(Number.isFinite));
    for (const [id, x, z, count, entry, exit, vol, area, fineVol, fineArea] of rays) {
        if (id !== index) continue;
        near(m.signedVolume / vol, 1, 0.006);
        near(m.area / area, 1, 0.006);
        near(m.signedVolume / fineVol, 1, 0.0003);
        near(m.area / fineArea, 1, 0.0003);
        const hits = intersections(m, x, z);
        assert.equal(hits.length, count);
        if (count) {
            near(hits[0], entry, 2e-5);
            near(hits[1], exit, 2e-5);
        }
    }
}
assert.ok((await tessellateStep(wasm, text, 0)).closed);
for (const [index, settings] of [[3, {}], [0.5, {}], [1, { deflection: 0 }], [1, { deflection: 2e3 }],
    [1, { deflection: NaN }], [1, { angular: 0.001 }], [1, { angular: 4 }], [1, { relative: 1 }]]) {
    await assert.rejects(tessellateStep(wasm, text, index, settings), RangeError);
}
