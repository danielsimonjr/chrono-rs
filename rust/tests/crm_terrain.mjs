// Run from the repository root after building the Wasm module. Replays crm-terrain.csv (the moving patch of the real
// CRMTerrain on the real ChFsiProblemCartesian, with the functors of SphParticleRelocator.cu) through createCrmTerrain
// with the tolerance of the native replay: counts, flags, indices and marker order exact, values within
// 1e-12 max(1, |reference|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCrmTerrain } from "../web/chrono.mjs";
import { replay, rows as parse } from "./common/sph_replay.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const { close, all, largest } = replay(1e-12);
const cases = new Map();
const at = id => cases.get(id) ?? cases.set(id, { summary: new Map(), sph: new Map(), bce: new Map(), moves: new Map() }).get(id);
const push = (m, k, v) => (m.get(k) ?? m.set(k, []).get(k)).push(v);
for (const r of parse(await readFile(new URL("crm-terrain.csv", import.meta.url), "utf8"))) {
    const c = at(r[1]), v = r.slice(2);
    switch (r[0]) {
        case 20: c.head = v; break;
        case 21: c.summary.set(v[0], v); break;
        case 22: push(c.sph, v[0], v); break;
        case 23: push(c.bce, v[0], v); break;
        case 24: push(c.moves, v[0], v); break;
    }
}
const flat = b => [...b.min, ...b.max];
let steps = 0;
for (const [, c] of cases) {
    const [spacing, layers, rho0, mu0, sx, sy, sz, buffer, shift] = c.head;
    const t = await createCrmTerrain(module, { spacing, layers, rho0, mu0, size: [sx, sy, sz], buffer, shift, compiledQuirks: true });
    const check = step => {
        const s = c.summary.get(step), r = t.state();
        assert.equal(r.moved, s[2] !== 0);
        assert.deepEqual([r.rear, r.front, r.shift], s.slice(3, 6));
        all(flat(r.rearBox), s.slice(6, 12), "rear box");
        all(flat(r.frontBox), s.slice(12, 18), "front box");
        assert.deepEqual(flat(r.frontGrid), s.slice(18, 24));
        all(flat(r.domain), s.slice(24, 30), "domain");
        const sph = c.sph.get(step), bce = c.bce.get(step);
        assert.equal(r.particles.length, sph.length);
        r.particles.forEach((p, i) => all([...p.position, ...p.rhoPresMu, ...p.velocity, ...p.tauDiag, ...p.tauOffDiag], sph[i].slice(2), "particle"));
        assert.equal(r.markers.length, bce.length);
        r.markers.forEach((m, i) => all([...m.position, ...m.rhoPresMu], bce[i].slice(2), "marker"));
    };
    check(-1);
    for (const [step, s] of c.summary) {
        if (step < 0) continue;
        for (const m of c.moves.get(step) ?? [])
            t.setParticle(m[1], { position: m.slice(2, 5), velocity: [0.1, -0.2, 0.3], density: rho0 * 1.01, pressure: 250, viscosity: mu0 * 2,
                tauDiag: [-250, -240, -260], tauOffDiag: [1, 2, 3] });
        t.synchronize(s[1]);
        check(step);
        steps++;
    }
    // A rejected particle state changes nothing.
    const before = JSON.stringify(t.state());
    assert.throws(() => t.setParticle(1e6, { position: [0, 0, 0], density: 1, viscosity: 1 }));
    assert.throws(() => t.setParticle(0, { position: [NaN, 0, 0], density: 1, viscosity: 1 }));
    assert.equal(JSON.stringify(t.state()), before);
}
assert.equal(steps, 13);
// Rejected patches: a negative shift and a patch above 2^16 grid points; the largest accepted patch stays below 96 MiB.
await assert.rejects(createCrmTerrain(module, { spacing: 0.1, size: [1, 1, 1], buffer: 0.1, shift: -1 }));
await assert.rejects(createCrmTerrain(module, { spacing: 1, layers: 1, size: [63, 31, 31], buffer: 1, shift: 1 }));
const big = await createCrmTerrain(module, { spacing: 1, layers: 1, size: [59, 29, 29], buffer: 1, shift: 1 });
const n = big.state().particles.length + big.state().markers.length;
assert.ok(n <= 65536 && big.synchronize(59));
const peak = memory.buffer.byteLength;
assert.ok(peak < 96 * 2 ** 20, `memory ${peak}`);
console.log(`crm_terrain: ${steps} synchronizations, largest relative error ${largest()}, ${n} markers at ${peak} bytes`);
