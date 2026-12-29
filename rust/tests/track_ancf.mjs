// The ANCF band tracks through Wasm against the rows of src/tests/rust/track-ancf.sh. Tolerances and their reasons as in
// track_ancf.rs, relative to the larger of 1 and the reference: 1e-12 for the shape, 1e-11 for the inertia; in motion
// 1e-10 m, 1e-4 N (4-node elements) or 5e-4 N and 3e-8 1/m of curvature (8-node elements).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// Keep the instance that holds the belt, to read its memory size.
let instance;
const instantiate = WebAssembly.instantiate.bind(WebAssembly);
WebAssembly.instantiate = async (...a) => {
    const r = await instantiate(...a);
    instance = r instanceof WebAssembly.Instance ? r : r.instance;
    return r;
};
const source = await readFile(process.argv[2]);
const file = path => readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8");
const all = (await readFile(new URL("track-ancf.csv", import.meta.url), "utf8")).trimEnd().split("\n")
    .map(l => l.split(",").map(Number));
const rows = (group, id) => all.filter(r => r[0] === group && r[1] === id).map(r => r.slice(2));
const one = (group, id) => { const r = rows(group, id); assert.equal(r.length, 1); return r[0]; };
const system = await createSystem(source);

// The texts of all files that an assembly names.
async function catalog(text, parts = {}) {
    for (const [, name] of text.matchAll(/"([^"]+\.json)"/g))
        if (!(name in parts)) { parts[name] = await file(name); await catalog(parts[name], parts); }
    return parts;
}
const assembly = side => file(`M113/track_assembly/M113_TrackAssemblyBandANCF_${side}.json`);
const files = { Left: await assembly("Left"), Right: await assembly("Right") };
const parts = { Left: await catalog(files.Left), Right: await catalog(files.Right) };
const angles = (text, v) => {
    const line = /"Ply Angles":\s*\[[^\]]*\]/;
    assert.ok(line.test(text));
    return text.replace(line, `"Ply Angles": [ ${v.join(", ")} ]`);
};
const error = (a, b) => {
    assert.equal(a.length, b.length);
    return a.reduce((m, v, i) => { const e = Math.abs(v - b[i]) / Math.max(1, Math.abs(b[i])); return e >= m || e !== e ? e : m; }, 0);
};
const frameError = (p, q, b) => {
    const sign = Math.sign(q.reduce((s, v, i) => s + v * b[3 + i], 0));
    return Math.max(error(p, b.slice(0, 3)), error(q.map(v => sign * v), b.slice(3, 7)));
};
const web = h => ({ nodes: h[0] ? 8 : 4, elements: [h[1], h[2]], constrainCurvature: h[3] === 1 });

const worst = { shape: 0, inertia: 0, treads: 0, nodes: 0, force: 0, tension: 0, curvature: 0 };
const check = (name, e, limit, what) => {
    assert.ok(e <= limit, `${what}: ${e}`);
    worst[name] = Math.max(worst[name], e);
};
for (const id of [0, 1, 2, 5]) {
    const h = one(0, id), side = id === 1 ? "Right" : "Left", layers = one(1, id);
    const build = compiledQuirks => system.trackAncfBelt(angles(files[side], layers.slice(20, 23)), parts[side], { web: web(h),
        contact: ["none", "nodes", "triangles"][h[4]], chassis: { position: h.slice(5, 8), rotation: h.slice(8, 12) },
        location: h.slice(12), compiledQuirks });
    const belt = build(true);
    for (const b of [belt, build(false)]) {
        assert.deepEqual(Object.values(b.counts), one(2, id));
        const local = b.elements.reduce((sum, e) => sum + e.length * (h[0] ? 9 : 6), 0);
        assert.equal(b.elementCoordinates, local);
        assert.equal(b.counts.states === local, id === 5);
    }
    const flat = m => [m.density, ...m.young, ...m.poisson, ...m.shear];
    assert.ok(error([...flat(belt.rubber), ...flat(belt.steel), belt.damping], [...layers.slice(0, 20), layers[23]]) <= 1e-15);
    // C++ keeps the contact material in single precision.
    assert.ok(error(Object.values(belt.contactMaterial), layers.slice(24)) <= 1e-7);
    for (const [s, ...r] of rows(3, id)) {
        const t = belt.treads[s];
        check("shape", frameError(t.position, t.rotation, r), 1e-12, `case ${id}, tread ${s}`);
        assert.equal(t.mass, r[7]);
        check("inertia", error([...t.com, ...t.inertia], r.slice(8)), 1e-11, `case ${id}, inertia ${s}`);
    }
    const shoes = belt.treads.length, per = list => list.length / shoes;
    for (const [s, k, ...r] of rows(4, id)) {
        const n = belt.nodes[s * per(belt.nodes) + k];
        check("shape", error([...n.position, ...n.slope, ...n.curvature], r), 1e-12, `case ${id}, node ${s} ${k}`);
        // The unstressed 8-node shell is the bent one; that of 4 nodes has the slope of the web.
        if (h[0]) assert.deepEqual(n.flatSlope, n.slope);
    }
    if (!h[0]) assert.ok(belt.nodes.some(n => error(n.flatSlope, n.slope) > 0.1));
    const size = h[0] ? 8 : 4;
    for (const [s, k, ...r] of rows(5, id)) {
        assert.deepEqual(belt.elements[s * per(belt.elements) + k], r.slice(0, size));
        check("shape", error([...belt.elementLengths, ...belt.layers.map(l => l.thickness),
            ...belt.layers.map(l => l.angle * Math.PI / 180)], r.slice(size)), 1e-12, `case ${id}, element ${s} ${k}`);
    }
    for (const [s, k, ...r] of rows(6, id)) {
        const c = belt.links[s * per(belt.links) + k];
        assert.deepEqual([c.node, c.tread, Number(c.fixedCurvature)], [r[0], r[1], r[9]]);
        check("shape", frameError(c.point, c.rotation, r.slice(2, 9)), 1e-12, `case ${id}, link ${s} ${k}`);
    }
    const [count, radius, , ...ids] = one(7, id);
    if (h[4] === 0) assert.equal(belt.contact, null);
    else {
        assert.ok(Math.abs(belt.contact.radius - radius) <= 1e-15);
        assert.equal(h[4] === 1 ? belt.nodes.length : belt.contact.faces.length, count);
        if (h[4] === 2) assert.deepEqual(belt.contact.faces.flat().slice(0, 40), ids);
    }
}

// The ring of shoes, turned by half a joint from the tread to the web and again to the next tread.
const shoe = system.trackBandShoe(parts.Left["M113/track_shoe/M113_TrackShoeBandANCF.json"]);
assert.deepEqual(shoe.ancf, { nodes: 4, elements: [3, 4], steelThickness: 0.00127, constrainCurvature: false });
const RING = 10, lengths = [0.055016, 0.03484];
assert.ok(Math.abs(shoe.pitch - lengths[0] - lengths[1]) < 1e-15);
function ringShoes(first) {
    let x = 0, z = 0;
    const list = Array.from({ length: RING }, (_, s) => {
        const [tread, middle] = lengths.map((l, k) => {
            const a = -(2 * s + k) * Math.PI / RING, d = [l * Math.cos(a), -l * Math.sin(a)];
            const f = { position: [x + d[0] / 2, 0, z + d[1] / 2], rotation: [Math.cos(a / 2), 0, Math.sin(a / 2), 0] };
            x += d[0];
            z += d[1];
            return f;
        });
        return { tread, web: middle, fixed: s === 0 };
    });
    const move = first.map((v, i) => v - list[0].tread.position[i]);
    for (const s of list) for (const f of [s.tread, s.web]) f.position = f.position.map((v, i) => v + move[i]);
    return list;
}
const ringText = angles(files.Left, [0.3, -0.2, 0.7]);
// The same layers without the quirks: the steel that the C++ reader keeps, written in the file.
const steelText = ringText.replace("[ 80.769e9, 80.769e9, 80.769e9 ]", JSON.stringify(one(1, 0).slice(17, 20)));
assert.notEqual(steelText, ringText);
for (const [id, force, curvature] of [[3, 1e-4, 0], [4, 5e-4, 3e-8]]) {
    const run = { shoes: ringShoes(rows(3, id)[0].slice(1, 4)), web: web(one(0, id)), gravity: [0.5, 0.3, -9.81],
        timeStep: 1e-3 };
    const motion = system.trackAncfMotion(ringText, parts.Left, { ...run, steps: 10, compiledQuirks: true });
    const summed = system.trackAncfMotion(steelText, parts.Left, run).steps[0];
    for (const [i, [step, ...r]] of rows(9, id).entries()) {
        assert.equal(step, i + 1);
        const size = r.length / RING;
        for (let s = 0; s < RING; s++) {
            const want = r.slice(size * s, size * (s + 1)), got = motion.steps[i][s];
            check("treads", frameError(got.position, got.rotation, want), 1e-10, `ring ${id}, step ${step}, tread ${s}`);
            check("force", Math.max(...got.tension.map((v, k) => Math.abs(v - want[7 + k]))), force, `ring ${id}, step ${step}`);
            if (i) continue;
            // ChTrackShoeBandANCF.h:63: the force of all connections of the edge.
            const sum = [0, 1, 2].map(k => want.slice(7).reduce((t, v, j) => j % 3 === k ? t + v : t, 0));
            check("tension", Math.max(...summed[s].tension.map((v, k) => Math.abs(v - sum[k]))), 1e-6, `ring ${id}, sum`);
            assert.ok(Math.max(...sum.map((v, k) => Math.abs(v - want[7 + k]))) > 0.1);
        }
    }
    const last = rows(10, id), size = id === 3 ? 6 : 9;
    assert.equal(motion.nodes.length, size * last.length);
    for (const [k, ...r] of last) {
        const x = motion.nodes.slice(size * k, size * (k + 1));
        check("nodes", error(x.slice(0, 6), r.slice(0, 6)), 1e-10, `ring ${id}, node ${k}`);
        check("curvature", error(x.slice(6), r.slice(6, size)), curvature, `ring ${id}, curvature ${k}`);
    }
}

const shapes = system.trackAncfShapes("primitives");
assert.equal(shapes.length, 3);
for (const [i, s] of shapes.entries()) {
    const r = one(11, i), f = s.surface;
    if (f) assert.deepEqual([f.data, ...f.range, Number(f.shrink !== null), f.shrink ?? r[4], Number(f.smooth),
        Number(s.wireframe), Number(f.undeformed)], r.slice(0, 8));
    assert.equal(Number(s.nodeDots !== null), r[8]);
    if (s.nodeDots !== null) assert.equal(s.nodeDots, r[9]);
}
assert.deepEqual(system.trackAncfShapes("none"), []);
assert.equal(system.trackAncfShapes("mesh").length, 3);
assert.throws(() => system.trackAncfShapes("other"), RangeError);

// Without the quirks: the steel of the file, and the own web in the inertia of each shoe.
const plain = system.trackAncfBelt(files.Left, parts.Left);
assert.equal(plain.steel.shear[0], 80.769e9);
assert.ok(plain.treads.every(t => Math.hypot(...t.com) < 0.05 && t.inertia[4] < 0.02));
assert.equal(plain.elements.length, 105 * 12);
assert.equal(system.trackAssembly(files.Left, parts.Left).template, "TrackAssemblyBandANCF");

// Refused input leaves the module usable.
const bad = [{ contact: "mesh" }, { web: { nodes: 5, elements: [1, 1] } }, { web: { nodes: 4, elements: [0, 1] } },
    { web: { nodes: 4, elements: [1, 65] } }, { web: { nodes: 4, elements: [1.5, 1] } }, { location: [0, NaN, 0] },
    { chassis: { position: [0, 0, 0], rotation: [1, 1, 0, 0] } }, { compiledQuirks: 1 }];
for (const options of bad)
    assert.throws(() => system.trackAncfBelt(files.Left, parts.Left, options), RangeError, JSON.stringify(options));
assert.throws(() => system.trackAncfBelt(files.Left, {}), RangeError);
const good = { shoes: ringShoes([0, 0, 0]), web: { nodes: 4, elements: [1, 1] }, timeStep: 1e-3 };
const change = (i, f) => good.shoes.map((s, k) => k === i ? { ...s, ...f } : s);
for (const options of [{ steps: 0 }, { steps: 65 }, { timeStep: 0 }, { timeStep: NaN }, { shoes: good.shoes.slice(0, 1) },
    { shoes: Array(65).fill(good.shoes[1]) }, { gravity: [0, 0] }, { chassisRotation: [2, 0, 0, 0] },
    { shoes: change(1, { fixed: 1 }) }, { shoes: change(1, { web: { position: [0, 0, 0], rotation: [0, 0, 0, 0] } }) },
    { web: { nodes: 8, elements: [1, 1], constrainCurvature: true } }])
    assert.throws(() => system.trackAncfMotion(files.Left, parts.Left, { ...good, ...options }), RangeError, JSON.stringify(options));
const again = system.trackAncfMotion(files.Left, parts.Left, { ...good, steps: 2 });
assert.deepEqual(again, system.trackAncfMotion(files.Left, parts.Left, { ...good, steps: 2 }));

// The finest belt that is accepted, in this instance, and one more element across the web refused.
const accepts = (n, nodes) => { try { return system.trackAncfBelt(files.Left, parts.Left,
    { web: { nodes, elements: [n, n] }, contact: "triangles" }).nodes.length; } catch { return 0; } };
const finest = {};
for (const nodes of [4, 8]) {
    let n = 1;
    while (accepts(n + 1, nodes)) n++;
    finest[nodes] = [n, accepts(n, nodes)];
    assert.ok(n > 4 && n < 64);
}
const memory = instance.exports.memory.buffer.byteLength / 2 ** 20;
assert.ok(memory < 96, `${memory} MiB`);
// The largest motion: 64 shoes and the finest web that the solver takes.
const many = Array.from({ length: 64 }, (_, i) => {
    const at = (k, r = 1.2) => ({ position: [r * Math.sin(k * Math.PI / 64), 0, -r * Math.cos(k * Math.PI / 64)],
        rotation: [Math.cos(k * Math.PI / 128), 0, -Math.sin(k * Math.PI / 128), 0] });
    return { tread: at(2 * i), web: at(2 * i + 1), fixed: i === 0 };
});
const moves = n => { try { system.trackAncfMotion(files.Left, parts.Left,
    { shoes: many, web: { nodes: 4, elements: [n, n] }, timeStep: 1e-4 }); return true; } catch { return false; } };
let grid = 1;
while (moves(grid + 1)) grid++;
const used = instance.exports.memory.buffer.byteLength / 2 ** 20;
console.log(`finest belts ${JSON.stringify(finest)}: ${memory} MiB; 64 moving shoes with ${grid} x ${grid} elements: ${used} MiB`);
console.log(Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(1)}`).join(", "));
assert.ok(used < 96, `${used} MiB`);
