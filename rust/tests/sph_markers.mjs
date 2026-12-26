// Marker types, reference arrays, node directions and the small marker functions through WebAssembly against the C++
// (src/tests/rust/sph-markers.sh): the CSV of sph_markers.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph, createSphRun, sphMarkerCodes } from "../web/chrono.mjs";
import { replay, rows } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const sph = await createSph(module);
const data = rows(await readFile(new URL("sph-markers.csv", import.meta.url), "utf8"));
const tagged = tag => data.filter(r => r[0] === tag).map(r => r.slice(1));
const main = replay(1e-15);
const rejects = f => assert.throws(f, RangeError);
// == for numbers, so that -0 equals 0.
const same = (a, b, what) => { assert.equal(a.length, b.length, what); a.forEach((x, i) => assert.ok(x === b[i], `${what}: ${a} for ${b}`)); };

const names = ["particle", "helper", "ghost", "wall", "rigid", "mesh1d", "mesh2d"];
for (const [code, type, own] of tagged(1)) {
    assert.equal(sph.markerType(code), names[type]);
    assert.equal(sphMarkerCodes[names[type]], own);
}
rejects(() => sph.markerType(NaN));

for (let c = 0; c < 5; c++) {
    const of = tag => tagged(tag).filter(r => r[0] === c).map(r => r.slice(1));
    const { counts: n, runs, meshRuns } = sph.markerRuns(of(2).flat());
    const row = r => [r.start, r.end, r.code, r.phase];
    assert.deepEqual(runs.map(row), of(3));
    assert.deepEqual(meshRuns.map(row), of(4));
    const bce = n.wall + n.rigid + n.mesh1d + n.mesh2d, rigid = n.fluid + n.wall;
    assert.deepEqual([n.helper, n.ghost, n.fluid, n.wall, n.rigid, n.mesh1d, n.mesh2d, bce, n.fluid + bce, n.fluid, rigid, rigid + n.rigid,
        rigid + n.rigid + n.mesh1d], of(5)[0]);
}
rejects(() => sph.markerRuns([-1, 4]));
rejects(() => sph.markerRuns([-1, 1e300]));
rejects(() => sph.markerRuns([]));

const mesh = d => ({ nodes: tagged(6).filter(r => r[0] === d).map(r => r.slice(2, 5)), along: tagged(6).filter(r => r[0] === d).map(r => r.slice(5)),
    elements: tagged(7).filter(r => r[0] === d).map(r => r.slice(1)) });
{
    const one = mesh(1), two = mesh(2);
    assert.equal(sph.directionText(one.nodes, one.along), String.fromCharCode(...tagged(8).map(r => r[1])));
    rejects(() => sph.directionText(one.nodes, one.along.slice(1)));
    sph.unitNodeDirections(two.nodes, two.elements).forEach((d, i) => main.all(d, two.along[i], "calculateDirectionsMesh2D"));
    const more = sph.unitNodeDirections([[5, 5, 5], ...two.nodes], two.elements.map(t => t.map(i => i + 1)));
    assert.deepEqual(more[0], [0, 0, 0]);
    more.slice(1).forEach((d, i) => main.all(d, two.along[i], "calculateDirectionsMesh2D"));
    rejects(() => sph.unitNodeDirections(two.nodes, [[0, 1, 1]]));
    rejects(() => sph.unitNodeDirections(two.nodes, [[0, 1, 9]]));
    const corner = [[0, 0, 0], [1, 0, 0], [0, 1, 0]];
    assert.deepEqual(sph.unitNodeDirections(corner, [[0, 1, 2]]), [[0, 0, 1], [0, 0, 1], [0, 0, 1]]);
    rejects(() => sph.unitNodeDirections(corner, [[0, 1, 2], [0, 2, 1]]));
}

const f = sph.markerFunctions;
for (const r of tagged(9)) assert.deepEqual(f.componentsBelow(r.slice(0, 4), r.slice(4, 8)), r.slice(8).map(x => x === 1));
for (const [invalid, x, is] of tagged(10)) assert.equal(f.isInvalid(invalid, x), is === 1);
rejects(() => f.isInvalid(-1, 2));
for (const [a, x, y, sum, square] of tagged(11)) main.all([f.saxpy(a, x, y), f.square(x)], [sum, square], "saxpy");
rejects(() => f.square(1e300));
for (const r of tagged(12)) {
    const row = r.slice(0, 4);
    same([f.fluidPressure(row), f.fluidViscosity(row), Number(f.isRigid(row))], r.slice(4), "Real4_y, Real4_z, Real4_boundary");
}
for (const r of tagged(13)) {
    const out = f.clearRow(r[0], r[1], r.slice(2, 7), r.slice(7, 10));
    same(out.matrix, r.slice(10, 15), "clearRow3");
    same(out.rhs, r.slice(16), "clearRow3");
    rejects(() => f.clearRow(r[0], 6, r.slice(2, 7), r.slice(7, 10)));
}
for (const r of tagged(14)) same(f.sgn(r.slice(0, 3)), r.slice(3), "sgn");
for (const r of tagged(15)) same(f.lidVelocity(r.slice(0, 3)), r.slice(3), "user_BC_U");
for (const r of tagged(16)) {
    same(f.pairToVector(r.slice(0, 2)), r.slice(2, 5), "ToChVector");
    same(f.vectorToFour(r.slice(5, 8), r[8]), r.slice(9, 13), "ToReal4");
    same(f.toUint3(r.slice(13, 16)), r.slice(16), "ToUint3");
}
rejects(() => f.toUint3([0.5, 0, 0]));
rejects(() => f.toUint3([2 ** 31, 0, 0]));

// The four CopySortedToOriginal functions, and GetPositions and GetVelocities by index.
{
    const data17 = tagged(17), order = data17.map(r => r[1]), codes = order.map(() => -1);
    const back = sorted => sph.copySortedToOriginal("all", { codes, order, sorted, original: sorted.map(v => v.map(() => 0)) });
    const four = back(data17.map(r => r.slice(2, 6))), sorted3 = data17.map(r => r.slice(2, 5)), three = back(sorted3);
    data17.forEach((r, i) => {
        for (const from of [6, 10, 20]) same(four[i], r.slice(from, from + 4), "CopySortedToOriginal R4");
        for (const from of [14, 17]) same(three[i], r.slice(from, from + 3), "CopySortedToOriginal R3");
    });
    for (const r of tagged(18)) {
        const list = Array.from(order, (_, k) => k === r[0] ? r[1] : k);
        same(sph.reorderMarkers(list, sorted3)[r[0]], r.slice(2, 5), "GetPositions");
        same(sph.reorderMarkers(list, three)[r[0]], r.slice(5, 8), "GetVelocities");
    }
}

// AddSphParticle on the second particle of a small tank.
const kinds = [{ problem: "cfd" }, { problem: "crm", granular: { rheology: "muOfI" } }, { problem: "crm", granular: { rheology: "mcc", mccVLambda: 2 } }];
for (const r of tagged(19)) {
    const run = await createSphRun(module, { ...kinds[r[0]], spacing: 0.1, h: r[17], soundSpeed: 30, zeroHeight: 1, layers: 2, box: { size: [0.3, 0.3, 0.3], sides: 1 } });
    const before = run.state();
    const particle = { position: r.slice(1, 4), density: r[4], pressure: r[5], viscosity: r[6], velocity: r.slice(7, 10), tauDiagonal: r.slice(10, 13),
        tauOffDiagonal: r.slice(13, 16), consolidationPressure: r[16] };
    rejects(() => run.setParticle(before.fluid, particle));
    rejects(() => run.setParticle(1, { ...particle, viscosity: -1 }));
    rejects(() => run.setParticle(1, { ...particle, tauOffDiagonal: [NaN, 0, 0] }));
    assert.deepEqual(run.state(), before);
    run.setParticle(1, particle);
    const after = run.state(), m = after.markers[1];
    main.all([...m.position, r[17], ...m.velocity, m.rho, m.pressure, m.viscosity, m.code, ...m.tauDiag, ...m.tauOff, ...m.mcc], r.slice(18), "AddSphParticle");
    assert.deepEqual(after.markers.filter((_, i) => i !== 1), before.markers.filter((_, i) => i !== 1));
}

// The largest arrays: one code or node more is refused.
{
    const n = 2 ** 17, w = (await WebAssembly.instantiate(module, {})).exports;
    const fill = (size, f) => { const at = w.mesh_values(size) >>> 0, v = new Float64Array(w.memory.buffer, at, size); for (let i = 0; i < size; i++) v[i] = f(i); };
    fill(n, i => i % 2);
    assert.equal(w.sph_marker_runs(), 7 + 4 * n);
    fill(n + 1, i => i % 2);
    assert.equal(w.sph_marker_runs(), 0);
    const nodes = 3 * n, grid = i => i >= nodes ? [0, 1, 2][i % 3] + Math.floor((i - nodes) / 3) % (n - 2)
        : [Math.floor(i / 3) % 3, Math.floor(i / 3) * 0.01, (Math.floor(i / 3) % 2) * 0.1][i % 3];
    fill(6 * n, grid);
    w.sph_unit_node_directions(n);
    fill(6 * n + 3, grid);
    assert.equal(w.sph_unit_node_directions(n), 0);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `${w.memory.buffer.byteLength}`);
    console.log(`sph_markers: ${data.length} rows, memory ${w.memory.buffer.byteLength} bytes`);
}
