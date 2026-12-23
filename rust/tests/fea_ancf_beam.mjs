// ChMaterialBeamANCF, ChElementBeamANCF_3243 and ChElementBeamANCF_3333 replayed through WebAssembly from the CSV
// files of fea_ancf_beam.rs, for both internal force methods. Tolerances match the native test: every record is
// compared as a whole, max|a - b| <= 1e-11 max(1, max|expected|, scale), where scale is the largest internal force of
// the case over its states; the mesh solves use 1e-8, and the static solution allows twice the difference of the two
// methods of Chrono in the fixture when that is larger (the static solve may amplify rounding of the Jacobian).
// Chrono pairs the shear correction factors with D0 the other way round than its documentation (see the
// native test). The element fixtures replay the compiled class and build their materials with
// shearPairing: "chrono"; their case 4 has different factors. Analytic tests apply a pure Green-Lagrange shear to a
// straight beam and compare the stress with the pairing that is selected.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createAncfBeam3243, createAncfBeam3333 } from "../web/chrono.mjs";
import { check, matVec, maxAbs, probe, rows, spec, stats } from "./common/replay.mjs";

const wasm = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOLERANCE = 1e-11;
const MESH_TOLERANCE = 1e-8;
const METHODS = ["continuous", "pre"];

// A record 1 of a case or of the material file after the code: kind, rho, E[3], nu[3], G[3], k1, k2.
const materialOf = (r, shearPairing = "documented") => ({ ...spec(r[0], r[1], r.slice(2, 5), r.slice(5, 8), r.slice(8, 11)), shearFactorY: r[11], shearFactorZ: r[12], shearPairing });

async function replayMaterial() {
    const api = await createAncfBeam3243(wasm);
    const all = (await rows(new URL("fea-ancf-beam-material.csv", import.meta.url))).map(([code, ...r]) => ({ code, r }));
    let different = 0;
    for (const { code, r } of all) {
        if (code === 2) {
            // Chrono divides by zero for nu = 0.5 (k = 0): its Dv is not finite; this port refuses the material.
            assert.equal(r[1], 0);
            assert.throws(() => api.material({ type: "isotropic", density: 1000, young: 2.0e7, poisson: r[0], shearFactorY: 0.83, shearFactorZ: 0.83 }));
            continue;
        }
        const m = api.material(materialOf(r));
        const g = r.slice(8, 11);
        const documented = [r[2], r[3], r[4], g[2], g[1] * r[12], g[0] * r[11]];
        const compiled = [r[2], r[3], r[4], g[2], g[1] * r[11], g[0] * r[12]];
        check("D0 as compiled by Chrono", r.slice(13, 19), compiled, 0, TOLERANCE);
        check("D0", m.d0, documented, 0, TOLERANCE);
        if (r[11] !== r[12]) {
            different++;
            assert.notEqual(m.d0[4], r[17]);
        } else check("D0 equals Chrono", m.d0, r.slice(13, 19), 0, TOLERANCE);
        check("D0 with the chrono pairing", api.material(materialOf(r, "chrono")).d0, r.slice(13, 19), 0, TOLERANCE);
        check("Dv", m.dv, r.slice(19, 28), 0, TOLERANCE);
        check("E_eps", m.eEps, r.slice(28, 64), 0, TOLERANCE);
        check("E_eps_Nu", m.eEpsNu, r.slice(64, 100), 0, TOLERANCE);
    }
    assert.equal(different, 2);
}

async function replayElements(url, n, create) {
    const s = n / 3;
    const all = (await rows(url)).map(([code, ...r]) => ({ code, r }));
    const scale = {};
    const states = {};
    const materials = {};
    for (const { code, r } of all) {
        if (code === 3) {
            scale[r[0]] = maxAbs(scale[r[0]] ?? 0, r.slice(3 + 2 * n, 3 + 3 * n));
            states[`${r[0]},${r[1]},${r[2]}`] = [r.slice(3, 3 + n), r.slice(3 + n, 3 + 2 * n)];
        }
        if (code === 1) materials[r[0]] = materialOf(r.slice(1), "chrono");
    }
    const w = probe(n);
    const elements = {};
    for (const { code, r } of all) {
        const id = r[0];
        switch (code) {
            case 1:
                break;
            case 2:
                elements[id] = [];
                for (const method of METHODS) elements[id].push(await create(method, r, materials[id]));
                elements[id].reference = r.slice(1, 1 + n);
                check("density", [elements[id][0].properties().density], [r[5 + n]], 0, TOLERANCE);
                break;
            case 4: {
                const sh = elements[id][0].shape(r.slice(1, 4), { thickness: 0, zoffset: 0 });
                check(`case ${id} shape`, [...sh.s, ...sh.dxi, ...sh.deta, ...sh.dzeta, sh.detJ0], r.slice(4, 5 + 4 * s), 0, TOLERANCE);
                break;
            }
            case 10: {
                const e = elements[id][0];
                e.state(elements[id].reference);
                check(`case ${id} M`, e.krm(0, 0, 1), r.slice(1, 1 + n * n), 0, TOLERANCE);
                break;
            }
            case 8:
                check(`case ${id} gravity`, elements[id][0].gravity(r.slice(1, 4)), r.slice(4, 4 + n), 0, TOLERANCE);
                break;
            case 3: {
                const label = `case ${id} method ${r[1]} state ${r[2]}`;
                const e = elements[id][r[1]];
                const st = e.state(r.slice(3, 3 + n), r.slice(3 + n, 3 + 2 * n));
                check(`${label} Fi`, st.forces, r.slice(3 + 2 * n, 3 + 3 * n), scale[id], TOLERANCE);
                check(`${label} Kw`, matVec(st.stiffness, w), r.slice(3 + 3 * n, 3 + 4 * n), 0, TOLERANCE);
                check(`${label} Rw`, matVec(st.damping, w), r.slice(3 + 4 * n, 3 + 5 * n), 0, TOLERANCE);
                const want = st.stiffness.map((k, i) => 0.7 * k + 1.3 * st.damping[i] + 2.1 * st.mass[i]);
                check(`${label} krm`, e.krm(0.7, 1.3, 2.1), want, 0, TOLERANCE);
                break;
            }
            case 9: {
                const [x, v] = states[`${id},${r[1]},${r[2]}`];
                const st = elements[id][r[1]].state(x, v);
                check(`case ${id} method ${r[1]} K`, st.stiffness, r.slice(3, 3 + n * n), 0, TOLERANCE);
                check(`case ${id} method ${r[1]} R`, st.damping, r.slice(3 + n * n, 3 + 2 * n * n), 0, TOLERANCE);
                break;
            }
            case 7: {
                const [x, v] = states[`${id},0,3`];
                const e = elements[id][0];
                const point = r.slice(1, 4);
                check(`case ${id} strain`, e.strain(x, point), r.slice(4, 13), 0, TOLERANCE);
                const st = e.stress(x, v, 0, point);
                check(`case ${id} stress`, st.stress, r.slice(13, 22), 0, TOLERANCE);
                check(`case ${id} von Mises`, [st.vonMises], r.slice(22, 23), 0, TOLERANCE);
                break;
            }
            case 5: {
                const [x] = states[`${id},0,2`];
                const e = elements[id][0];
                const f = r.slice(4, 10);
                const line = e.lineLoad(x, r[1], f);
                const volume = e.load(x, r.slice(1, 4), f, { volume: true });
                check("Qi line", line.generalizedForce, r.slice(10, 10 + n), 0, TOLERANCE);
                check("detJ line", [line.jacobian], r.slice(10 + n, 11 + n), 0, TOLERANCE);
                check("Qi volume", volume.generalizedForce, r.slice(11 + n, 11 + 2 * n), 0, TOLERANCE);
                check("detJ volume", [volume.jacobian], r.slice(11 + 2 * n, 12 + 2 * n), 0, TOLERANCE);
                break;
            }
            case 12: {
                const [x, v] = states[`${id},0,2`];
                const e = elements[id][0];
                check(`case ${id} point`, e.point(x, [r[1], 0, 0]), r.slice(2, 5), 0, TOLERANCE);
                check(`case ${id} velocity`, e.point(v, [r[1], 0, 0]), r.slice(5, 8), 0, TOLERANCE);
                check(`case ${id} tangent`, e.tangent(x, r[1]), r.slice(8, 11), 0, TOLERANCE);
                break;
            }
            default:
                assert.fail(`record ${code}`);
        }
    }
}

async function replayMesh(url, d, makeApi, element) {
    const all = await rows(url);
    const fixed = new Set(all.filter(r => r[0] === 10 && r[2 + d] === 1).map(r => r[1]));
    const build = async method => {
        const mesh = (await makeApi()).mesh([0, 0, -9.81]);
        mesh.setCompiledQuirks(true);
        for (const r of all.filter(r => r[0] === 10)) mesh.addNode({ coordinates: r.slice(2, 2 + d), force: r.slice(3 + d, 6 + d) }, r[2 + d] === 1);
        for (const r of all.filter(r => r[0] === 11)) mesh.addElement(r.slice(2), element(method));
        return mesh;
    };
    // The sensitivity of the static solve: the difference of the two methods of Chrono in the fixture.
    const staticRows = all.filter(r => r[0] === 12);
    const gap = Math.max(...staticRows.filter(a => a[1] === 0).map(a => {
        const b = staticRows.find(b => b[1] === 1 && b[2] === a[2]);
        const top = Math.max(1, ...a.slice(3, 3 + d).map(Math.abs));
        return Math.max(...a.slice(3, 3 + d).map((v, k) => Math.abs(v - b[3 + k]))) / top;
    }));
    const staticTolerance = Math.max(MESH_TOLERANCE, 2 * gap);
    console.log(`static tolerance ${staticTolerance.toExponential(2)} (difference of the methods of Chrono ${gap.toExponential(2)})`);
    for (const [m, method] of METHODS.entries()) {
        let mesh = await build(method);
        mesh.solveStatic();
        const staticState = mesh.state();
        for (const r of staticRows.filter(r => r[1] === m)) check(`static method ${m} node ${r[2]}`, staticState.nodes[r[2]].coordinates, r.slice(3, 3 + d), 0, staticTolerance);
        mesh = await build(method);
        staticState.nodes.forEach((_, i) => {
            if (fixed.has(i)) return;
            const v = Array.from({ length: d / 3 }, (_, s) => [0.01 * s, 0.05 * i, 0.1 + 0.02 * s]).flat();
            mesh.setVelocity(i, v);
        });
        const steps = all.filter(r => r[0] === 13 && r[1] === m);
        assert.equal(steps.length, 10);
        for (const r of steps) {
            mesh.step(0.002);
            const st = mesh.state();
            check("time", [st.time], r.slice(3, 4), 0, MESH_TOLERANCE);
            st.nodes.forEach((n, i) => check(`method ${m} step ${r[2]} node ${i}`, [...n.coordinates, ...n.velocity], r.slice(4 + 2 * d * i, 4 + 2 * d * (i + 1)), 0, MESH_TOLERANCE));
        }
    }
}

// One instance holds one element and one mesh, so every element and mesh gets its own instance.
async function replayClass(files, n, d, makeApi, dims) {
    await replayElements(files.element, n, async (method, r, material) => {
        const h = r.slice(1 + n);
        const api = await makeApi();
        return api.element(r.slice(1, 1 + n), { ...dims(h), alpha: h[3], method, material });
    });
    const mat = { type: "orthotropic", density: 1500, e: [3.0e7, 1.0e7, 1.0e7], nu: [0.3, 0.25, 0.2], g: [4.0e6, 3.0e6, 2.5e6], shearFactorY: 0.7, shearFactorZ: 0.7 };
    await replayMesh(files.mesh, d, makeApi, method => ({ ...dims([0.5, 0.05, 0.03]), alpha: 0.01, method, material: mat }));
}

async function rejections() {
    const api = await createAncfBeam3243(wasm);
    const iron = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3, shearFactorY: 0.83, shearFactorZ: 0.83 };
    const x = Array.from({ length: 24 }, () => 0);
    [0, 0.5].forEach((px, n) => { x[12 * n] = px; x[12 * n + 3] = 1; x[12 * n + 7] = 1; x[12 * n + 11] = 1; });
    const spec = { lengthX: 0.5, thicknessY: 0.05, thicknessZ: 0.03, material: iron };
    assert.throws(() => api.element(x, { ...spec, lengthX: 0 }));
    assert.throws(() => api.element(x, { ...spec, alpha: -1 }));
    assert.throws(() => api.element(x, { ...spec, material: { ...iron, poisson: 0.5 } }));
    assert.throws(() => api.element(x, { ...spec, material: { ...iron, shearFactorY: 0 } }));
    assert.throws(() => api.element(x.slice(1), spec));
    const e = api.element(x, spec);
    assert.throws(() => e.krm(1, 0, 0));
    assert.throws(() => e.state(x.map((v, i) => (i === 3 ? NaN : v))));
    assert.throws(() => e.stress(x, x.map(() => 0), 3, [0, 0, 0]));
    assert.ok(e.state(x).forces.every(v => Math.abs(v) < 1e-3));
    assert.throws(() => api.mesh().addNode({ coordinates: [0, 0, 0] }));
    assert.throws(() => api.mesh().addElement([0], spec));
}

// Coordinates of a straight beam after the affine map f (rows): positions f p, slopes the columns of f.
const affine = (nodes, gradientX, f) => nodes.flatMap(p => {
    const column = c => [f[0][c], f[1][c], f[2][c]];
    return [...f.map(row => row[0] * p[0] + row[1] * p[1] + row[2] * p[2]), ...(gradientX ? column(0) : []), ...column(1), ...column(2)];
});
// The symmetric stretch whose Green-Lagrange strain is a pure shear e in the plane of the axes i and j.
const pureShear = (i, j, e) => {
    const [u1, u2] = [Math.sqrt(1 + 2 * e), Math.sqrt(1 - 2 * e)];
    const f = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    f[i][i] = f[j][j] = (u1 + u2) / 2;
    f[i][j] = f[j][i] = (u1 - u2) / 2;
    return f;
};

async function pureShearStress() {
    const g = [5.0e6, 3.0e6, 2.0e6];
    const [k1, k2, e] = [0.6, 0.9, 0.01];
    const base = { type: "orthotropic", density: 1500, e: [3.0e7, 1.0e7, 1.0e7], nu: [0.3, 0.25, 0.2], g, shearFactorY: k1, shearFactorZ: k2 };
    const identity = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    // [plane, stress index, documented factor, compiled factor]
    const planes = [[[0, 1], 1, g[0] * k1, g[0] * k2], [[0, 2], 2, g[1] * k2, g[1] * k1], [[1, 2], 5, g[2], g[2]]];
    const beams = [
        ["3243", await createAncfBeam3243(wasm), [[0, 0, 0], [0.8, 0, 0]], true, { lengthX: 0.8, thicknessY: 0.05, thicknessZ: 0.03 }],
        ["3333", await createAncfBeam3333(wasm), [[0, 0, 0], [0.8, 0, 0], [0.4, 0, 0]], false, { thicknessY: 0.05, thicknessZ: 0.03 }],
    ];
    for (const [name, api, nodes, gradientX, dims] of beams) {
        for (const [pairing, choose] of [["documented", 2], ["chrono", 3]]) {
            const element = api.element(affine(nodes, gradientX, identity), { ...dims, alpha: 0, material: { ...base, shearPairing: pairing } });
            for (const [[i, j], index, ...factors] of planes) {
                const state = affine(nodes, gradientX, pureShear(i, j, e));
                const strain = element.strain(state, [0.1, -0.2, 0.3]);
                strain.forEach((v, k) => assert.ok(Math.abs(v - (k === 3 * i + j || k === 3 * j + i ? e : 0)) < 1e-12, `${name} strain ${k}`));
                const { stress } = element.stress(state, state.map(() => 0), 0, [0.1, -0.2, 0.3]);
                const want = 2 * factors[choose - 2] * e;
                assert.ok(Math.abs(stress[index] - want) < 1e-9 * want, `${name} plane ${i}${j} ${pairing}: ${stress[index]} against ${want}`);
                stress.forEach((v, k) => assert.ok(k === 3 * i + j || k === 3 * j + i || Math.abs(v) < 1e-6, `${name} component ${k}`));
            }
        }
    }
}

await replayMaterial();
await pureShearStress();
await replayClass({ element: new URL("fea-ancf-beam-3243-element.csv", import.meta.url), mesh: new URL("fea-ancf-beam-3243-mesh.csv", import.meta.url) }, 24, 12, () => createAncfBeam3243(wasm), h => ({ lengthX: h[0], thicknessY: h[1], thicknessZ: h[2] }));
await replayClass({ element: new URL("fea-ancf-beam-3333-element.csv", import.meta.url), mesh: new URL("fea-ancf-beam-3333-mesh.csv", import.meta.url) }, 27, 9, () => createAncfBeam3333(wasm), h => ({ thicknessY: h[1], thicknessZ: h[2] }));
await rejections();
console.log(`fea_ancf_beam: ${stats.compared} values, worst relative error ${stats.worst.toExponential(2)}`);
