// Replay tire-fea.csv (src/tests/rust/tire-fea.sh) through the Wasm build:
// meshes, mass properties, pressure loads and internal forces of the
// deformable FEA tires, with the tolerances of tire_fea.rs (geometry 1e-12
// absolute, masses 1e-12 relative, pressure 1e-11 and internal forces 1e-11
// relative to the largest value of the tire). Then the rejections and the
// memory of the largest accepted mesh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaTire } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("tire-fea.csv", import.meta.url), "utf8");
const data = file => readFile(new URL(`../../data/vehicle/${file}`, import.meta.url), "utf8");
const table = new Map();
for (const line of csv.trim().split("\n")) {
    const v = line.split(",").map(Number);
    const key = `${v[0]},${v[1]}`;
    if (!table.has(key)) table.set(key, []);
    table.get(key).push([v[2], v.slice(3)]);
}
const rows = (id, record) => table.get(`${id},${record}`) ?? [];
const close = (a, b, tol, what) => {
    assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} vs ${b} (tolerance ${tol})`);
    return Math.abs(a - b);
};

async function tire(id) {
    switch (id) {
        case 0: { const t = await createFeaTire(module, await data("hmmwv/tire/HMMWV_ANCF4Tire.json"));
            assert.ok(t.setDivisions(6, 2, 4, 6)); return t; }
        case 1: { const t = await createFeaTire(module, await data("hmmwv/tire/HMMWV_ANCF8Tire.json"));
            assert.ok(t.setDivisions(4, 1, 1, 2)); return t; }
        case 2: { const t = await createFeaTire(module, "ancf-toroidal");
            assert.ok(t.setToroidal(0.3, 0.15, 0.012, 6, 4)); return t; }
        case 3: { const t = await createFeaTire(module, await data("hmmwv/tire/HMMWV_ReissnerTire.json"));
            assert.ok(t.setDivisions(6, 2, 4, 2)); assert.ok(t.setLugCopies(2)); return t; }
        case 4: { const t = await createFeaTire(module, "reissner-toroidal");
            assert.ok(t.setToroidal(0.3, 0.15, 0.012, 6, 4)); return t; }
        case 5: return createFeaTire(module, "hmmwv-ancf4");
        case 6: return createFeaTire(module, "hmmwv-ancf8");
        case 7: return createFeaTire(module, "hmmwv-ancf4-lumped");
        case 8: return createFeaTire(module, "hmmwv-reissner");
        case 9: { const t = await createFeaTire(module, "hmmwv-ancf4-lumped");
            assert.ok(t.setDivisions(5, 1, 1, 2)); return t; }
    }
}

// Columns of a node of nodes(): kind, position, slope, curvature, rotation, velocity,
// slope rate, curvature rate, angular velocity.
function recordOne(n) {
    const pos = Array.from(n.slice(1, 4)), vel = Array.from(n.slice(14, 17));
    switch (n[0]) {
        case 0: return [...pos, ...n.slice(4, 7), ...vel];
        case 1: return [...pos, ...n.slice(4, 10), ...vel];
        case 2: return [...pos, ...n.slice(10, 14), ...vel];
        default: return [...pos, ...vel];
    }
}
function stateFrom(nodes, perturbed) {
    const state = nodes.map(n => Float64Array.from(n));
    for (const [i, r] of perturbed) {
        const n = state[i];
        n.set(r.slice(0, 3), 1);
        if (n[0] === 2) { n.set(r.slice(3, 7), 10); n.set(r.slice(7, 10), 14); n.set(r.slice(10, 13), 23); }
        else if (n[0] === 0) { n.set(r.slice(3, 6), 4); n.set(r.slice(6, 9), 14); n.set(r.slice(9, 12), 17); }
        else if (n[0] === 1) {
            n.set(r.slice(3, 9), 4); n.set(r.slice(9, 12), 14); n.set(r.slice(12, 15), 17); n.set(r.slice(15, 18), 20);
        } else n.set(r.slice(3, 6), 14);
    }
    return state;
}
function compareForces(nodes, q, reference, relative, what) {
    const offsets = [];
    let at = 0;
    for (const n of nodes) { offsets.push(at); at += [6, 9, 6, 3][n[0]]; }
    assert.equal(q.length, at);
    const scale = Math.max(...reference.flatMap(([, r]) => r.map(Math.abs)));
    assert.ok(scale > 0);
    let worst = 0;
    for (const [i, r] of reference)
        r.forEach((v, c) => { worst = Math.max(worst, close(q[offsets[i] + c], v, relative * scale, what) / scale); });
    return worst;
}

const report = [];
let ties = 0;
for (let id = 0; id < 10; id++) {
    const t = await tire(id);
    const f = rows(id, 11)[0][1];
    const count = t.build({ position: f.slice(0, 3), rotation: f.slice(3, 7), velocity: f.slice(7, 10),
        angularVelocity: f.slice(10, 13) }, true);
    const summary = rows(id, 0)[0][1];
    assert.equal(count, summary[0]);
    const spec = t.spec();
    assert.deepEqual([spec.radius, spec.rimRadius, spec.width, spec.defaultPressure], summary.slice(4, 8));
    const nodes = t.nodes();
    const elements = t.elements();
    const links = t.links();
    assert.equal(elements.length, summary[1]);
    assert.equal(links.rim.length, summary[2]);
    assert.equal(links.lugs.length, summary[3]);
    let geometry = 0;
    for (const [i, r] of rows(id, 1)) {
        const got = recordOne(nodes[i]);
        assert.equal(got.length, r.length);
        got.forEach((v, k) => { geometry = Math.max(geometry, close(v, r[k], 1e-12, `tire ${id} node ${i}`)); });
    }
    for (const [i, r] of rows(id, 2)) {
        const e = elements[i];
        assert.deepEqual(e.nodes, r.slice(0, e.nodes.length));
        if (e.region === 4) continue;
        close(e.lengths[0], r[e.nodes.length], 1e-12, "length");
        close(e.lengths[1], r[e.nodes.length + 1], 1e-12, "length");
        assert.equal(e.layers, r[e.nodes.length + 2]);
    }
    if (rows(id, 3).length) assert.deepEqual(links.rim, rows(id, 3).map(([, r]) => r[0]));
    // Lug links: the node must match. A different triangle must share an edge with the
    // compiled one: the single rounding tie of tire_fea.rs (tire 3, link 10).
    rows(id, 4).forEach(([, r], k) => {
        const [node, ...tri] = links.lugs[k];
        assert.equal(node, r[0]);
        const want = r.slice(1, 4);
        if (tri.some((n, q) => n !== want[q])) {
            assert.equal(tri.filter(n => want.includes(n)).length, 2, `tire ${id} lug link ${k}`);
            ties++;
        }
    });
    const mp = t.mass(true);
    const m = rows(id, 5)[0][1];
    const scale = Math.max(1e-300, ...m.map(Math.abs));
    let massError = 0;
    [mp.mass, ...mp.com, ...mp.inertia].forEach((v, k) => {
        massError = Math.max(massError, close(v, m[k], 1e-12 * scale, `tire ${id} mass ${k}`) / scale);
    });
    const nodeScale = Math.max(1e-300, ...rows(id, 6).map(([, r]) => Math.abs(r[0])));
    for (const [i, r] of rows(id, 6)) close(mp.nodeMasses[i], r[0], 1e-12 * nodeScale, "node mass");
    const pressure = compareForces(nodes, t.pressure(150e3), rows(id, 7), 1e-11, `tire ${id} pressure`);
    let force = 0;
    if (rows(id, 10).length) {
        const q = t.internalForces(stateFrom(nodes, rows(id, 10)), true);
        force = compareForces(nodes, q, rows(id, 8), 1e-11, `tire ${id} internal force`);
    }
    report.push(`tire ${id}: geometry ${geometry.toExponential(1)}, mass ${massError.toExponential(1)}, ` +
        `pressure ${pressure.toExponential(1)}, force ${force.toExponential(1)}`);
}
console.log(report.join("\n"));
assert.ok(ties <= 1, `${ties} lug links differ from the compiled triangles`);

// Rejections leave the tire and its mesh unchanged.
{
    const t = await createFeaTire(module, "hmmwv-ancf4-lumped");
    assert.ok(t.setDivisions(5, 1, 1, 2));
    assert.equal(t.build({}, false), 45);
    const before = t.nodes();
    assert.equal(t.setDivisions(2, 1, 1, 1), false);
    assert.equal(t.setDivisions(513, 1, 1, 1), false);
    assert.equal(t.setToroidal(0.3, 0.1, 0.01, 6, 4), false);
    assert.equal(t.setLugCopies(3), false);
    assert.equal(t.build({ rotation: [2, 0, 0, 0] }), 0);
    assert.deepEqual(t.nodes(), before);
    assert.equal(t.spec().divisionsWidth, 8);
    assert.equal(t.internalForces([before[0]]), null);
    const kind = before.map(n => Float64Array.from(n));
    kind[0][0] = 2;
    assert.equal(t.internalForces(kind), null);
    await assert.rejects(createFeaTire(module, "{"));
    await assert.rejects(createFeaTire(module, " ".repeat((1 << 20) + 1)));
}

// The largest accepted mesh (20000 nodes) and one division more; Wasm memory stays below 96 MiB.
{
    const t = await createFeaTire(module, "ancf-toroidal");
    assert.ok(t.setToroidal(0.3, 0.1, 0.01, 78, 255));
    assert.equal(t.setToroidal(0.3, 0.1, 0.01, 79, 255), false);
    assert.equal(t.build({}, false), 78 * 256);
    const q = t.pressure(2e5);
    assert.equal(q.length, 6 * 78 * 256);
    const mp = t.mass(false);
    assert.ok(mp.mass > 0);
    const forces = t.internalForces(t.nodes(), false);
    assert.equal(forces.length, q.length);
    assert.equal(t.elements().length, 78 * 255);
    assert.ok(t.memoryBytes() < 96 * 1024 * 1024, `memory ${t.memoryBytes()}`);
    console.log(`largest mesh: memory ${(t.memoryBytes() / 1048576).toFixed(1)} MiB`);
}
console.log("tire_fea.mjs: ok");
