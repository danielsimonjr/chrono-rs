// Replay of the element records of the compact-shape ANCF fixtures through WebAssembly; the record layouts
// are described in common/solid_replay.rs (codes 13 and 14 belong to the bricks). Every record is compared as a whole,
// max|a - b| <= tolerance max(1, max|expected|, scale), where scale is the largest internal force of the case.
import assert from "node:assert/strict";
import { check, matVec, maxAbs, probe, rows } from "./replay.mjs";

export const TOLERANCE = 1e-11;
export const METHODS = ["continuous", "pre"];

// class: { n, densityIndex, build(method, header, records) -> element handle of the wasm API }
export async function replayElements(url, cls) {
    const { n } = cls;
    const s = n / 3;
    const all = (await rows(url)).map(([code, ...r]) => ({ code, r }));
    const scale = {};
    const states = {};
    const layers = {};
    for (const { code, r } of all) {
        if (code === 3) {
            scale[r[0]] = maxAbs(scale[r[0]] ?? 0, r.slice(3 + 2 * n, 3 + 3 * n));
            states[`${r[0]},${r[1]},${r[2]}`] = [r.slice(3, 3 + n), r.slice(3 + n, 3 + 2 * n)];
        }
        if (code === 1) (layers[r[0]] ??= []).push(r);
    }
    const w = probe(n);
    const elements = {};
    const counts = {};
    for (const { code, r } of all) {
        counts[code] = (counts[code] ?? 0) + 1;
        const id = r[0];
        switch (code) {
            case 1:
            case 6:
                break;
            case 2: {
                elements[id] = [];
                for (const [m, method] of METHODS.entries()) {
                    const e = await cls.build(method, r.slice(1), layers[id]);
                    assert.equal(e.properties().method, method);
                    elements[id].push(e);
                }
                check("density", [elements[id][0].properties().density], [r[1 + cls.densityIndex]], 0, TOLERANCE);
                elements[id].reference = r.slice(1, 1 + n);
                break;
            }
            case 4: {
                const sh = elements[id][0].shape(r.slice(2, 5), { thickness: r[5], zoffset: r[6] });
                check(`case ${id} shape`, [...sh.s, ...sh.dxi, ...sh.deta, ...sh.dzeta, sh.detJ0], r.slice(7, 8 + 4 * s), 0, TOLERANCE);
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
                const point = r.slice(2, 5);
                check(`case ${id} section ${r[1]} strain`, e.strain(x, point), r.slice(5, 14), 0, TOLERANCE);
                const st = e.stress(x, v, r[1], point);
                check(`case ${id} section ${r[1]} stress`, st.stress, r.slice(14, 23), 0, TOLERANCE);
                check(`case ${id} section ${r[1]} von Mises`, [st.vonMises], r.slice(23, 24), 0, TOLERANCE);
                break;
            }
            case 5: {
                const [x] = states[`${id},0,2`];
                const e = elements[id][0];
                const f = r.slice(4, 10);
                const surface = e.load(x, [r[1], r[2], 0], f);
                const volume = e.load(x, [r[1], r[2], r[3]], f, { volume: true });
                check("Qi surface", surface.generalizedForce, r.slice(10, 10 + n), 0, TOLERANCE);
                check("detJ surface", [surface.jacobian], r.slice(10 + n, 11 + n), 0, TOLERANCE);
                check("Qi volume", volume.generalizedForce, r.slice(11 + n, 11 + 2 * n), 0, TOLERANCE);
                check("detJ volume", [volume.jacobian], r.slice(11 + 2 * n, 12 + 2 * n), 0, TOLERANCE);
                break;
            }
            case 12: {
                const [x, v] = states[`${id},0,2`];
                const e = elements[id][0];
                check(`case ${id} point`, e.point(x, [r[1], r[2], 0]), r.slice(3, 6), 0, TOLERANCE);
                check(`case ${id} velocity`, e.point(v, [r[1], r[2], 0]), r.slice(6, 9), 0, TOLERANCE);
                check(`case ${id} normal`, e.normal(x, r[1], r[2]), r.slice(9, 12), 0, TOLERANCE);
                break;
            }
            case 13: {
                const [x] = states[`${id},0,2`];
                const volume = elements[id][0].load(x, r.slice(1, 4), r.slice(4, 10), { volume: true });
                check("Qi", volume.generalizedForce, r.slice(10, 10 + n), 0, TOLERANCE);
                check("detJ", [volume.jacobian], r.slice(10 + n, 11 + n), 0, TOLERANCE);
                break;
            }
            case 14: {
                const [x, v] = states[`${id},0,2`];
                const e = elements[id][0];
                check(`case ${id} point`, e.point(x, r.slice(1, 4)), r.slice(4, 7), 0, TOLERANCE);
                check(`case ${id} velocity`, e.point(v, r.slice(1, 4)), r.slice(7, 10), 0, TOLERANCE);
                break;
            }
            default:
                assert.fail(`record ${code}`);
        }
    }
    return counts;
}
