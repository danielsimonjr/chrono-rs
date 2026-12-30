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

// The equator has unit radius. Preserve distinct sine and cosine at π/4.
{
    const t = await createFeaTire(module, "reissner-toroidal");
    assert.ok(t.setToroidal(0.75, 0.25, 0.012, 8, 4));
    const sine = 0.7071067811865475;
    for (const quirks of [false, true]) {
        assert.equal(t.build({}, quirks), 40);
        const nodes = t.nodes();
        assert.deepEqual(Array.from(nodes[7].slice(1, 4)), [Math.SQRT1_2, 0, sine]);
        assert.equal(nodes[3][2], 0.25 * sine);
        assert.equal(nodes[1][2], -0.25 * sine);
    }
}

const report = [];
for (let id = 0; id < 10; id++) {
    const t = await tire(id);
    const f = rows(id, 11)[0][1];
    const count = t.build({ position: f.slice(0, 3), rotation: f.slice(3, 7), velocity: f.slice(7, 10),
        angularVelocity: f.slice(10, 13) }, true);
    const summary = rows(id, 0)[0][1];
    assert.equal(count, summary[0]);
    const spec = t.spec();
    assert.deepEqual([spec.radius, spec.rimRadius, spec.width, spec.defaultPressure], summary.slice(4, 8));
    // GetTemplateName of ChANCFTire and ChReissnerTire; ChDeformableTire GetAddedMass and GetAddedInertia are zero.
    assert.equal(spec.templateName, [3, 4, 8].includes(id) ? "ReissnerTire" : "ANCFTire");
    assert.deepEqual([spec.addedMass, ...spec.addedInertia], [0, 0, 0, 0]);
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
    // Lug links: the node and the triangle of each ChLinkNodeFace.
    rows(id, 4).forEach(([, r], k) => assert.deepEqual(links.lugs[k], r, `tire ${id} lug link ${k}`));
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

// Tire 10: the full-size ReissnerTire file, 400 lug links with the compiled triangles.
{
    const t = await createFeaTire(module, await data("hmmwv/tire/HMMWV_ReissnerTire.json"));
    const f = rows(10, 11)[0][1];
    const count = t.build({ position: f.slice(0, 3), rotation: f.slice(3, 7), velocity: f.slice(7, 10),
        angularVelocity: f.slice(10, 13) }, true);
    assert.equal(count, rows(10, 0)[0][1][0]);
    const lugs = t.links().lugs;
    assert.equal(lugs.length, 400);
    // The Wasm sine and cosine may differ from the native ones by one ulp, which can flip a
    // lug point in the mirror plane of two triangles that share an edge. Accept the other
    // triangle only for such a tie: a shared edge and fits of AttachNodeToShell (computed
    // as utils::PointTrianglePlaneDistance does) equal within 1e-12.
    const nodes = t.nodes();
    const pos = i => Array.from(nodes[i].slice(1, 4));
    const sub = (a, b) => a.map((v, k) => v - b[k]);
    const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const fit = (tri, b) => {
        const [a1, a2, a3] = tri.map(pos);
        const dx = sub(a2, a1), dy = sub(a3, a1);
        let n = cross(dx, dy);
        const inv = 1 / Math.sqrt(dot(n, n));
        n = n.map(v => v * inv);
        const dist = dot(sub(b, a1), n);
        const wp = sub(sub(b, n.map(v => v * dist)), a1);
        const d00 = dot(dx, dx), d01 = dot(dx, dy), d11 = dot(dy, dy), d20 = dot(wp, dx), d21 = dot(wp, dy);
        const den = d00 * d11 - d01 * d01;
        const u = (d11 * d20 - d01 * d21) / den, v = (d00 * d21 - d01 * d20) / den, w = 1 - u - v;
        const inside = u >= 0 && v >= 0 && u + v <= 1;
        return Math.abs(dist) + (inside ? 0 : Math.max(0, -u) + Math.max(0, -v) + Math.max(0, -w));
    };
    let ties = 0;
    rows(10, 4).forEach(([, r], k) => {
        const [node, ...tri] = lugs[k];
        assert.equal(node, r[0], `tire 10 lug link ${k} node`);
        const want = r.slice(1, 4);
        if (tri.every((n, q) => n === want[q])) return;
        assert.equal(tri.filter(n => want.includes(n)).length, 2, `tire 10 lug link ${k}`);
        close(fit(tri, pos(node)), fit(want, pos(node)), 1e-12, `tire 10 lug link ${k} fit`);
        ties++;
    });
    console.log(`tire 10: ${ties} of 400 lug links take the mirror triangle of a tie`);
    // Five measured with the Wasm build of this crate; the native replay has none.
    assert.ok(ties <= 5, `${ties} lug links differ from the compiled triangles`);
}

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
// ChFEATire::Initialize, the rim connections and ReportTireForce (tire-fea-links.csv, tire-fea-links.sh).
const linkCsv = (await readFile(new URL("tire-fea-links.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
const add = (a, b) => a.map((x, i) => x + b[i]);
const sub = (a, b) => a.map((x, i) => x - b[i]);
const scale = (a, k) => a.map(x => x * k);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const linkRows = (id, record) => linkCsv.filter(r => r[0] === id && r[1] === record).map(r => r.slice(3));
for (let id = 0; id < 5; id++) {
    const t = await tire(id);
    const f = rows(id, 11)[0][1];
    const frame = { position: f.slice(0, 3), rotation: f.slice(3, 7), velocity: f.slice(7, 10), angularVelocity: f.slice(10, 13) };
    const skin = t.assemble(frame, { offset: 0.1, contact: { surface: "triangles", size: 0.004 } }, true);
    assert.deepEqual(skin.contact.faces, linkRows(id, 2));
    const a = t.assemble(frame, { offset: 0.1 }, true);
    const summary = linkRows(id, 0)[0];
    assert.equal(a.pressure, summary[3]);
    assert.deepEqual([a.contact.surface, a.contact.size, t.nodes().length], ["nodes", summary[17], summary[16]]);
    assert.deepEqual(t.surfaceFaces(), linkRows(id, 1));
    linkRows(id, 3).forEach((r, k) => {
        const c = a.rim[k];
        assert.deepEqual([c.node, c.fixed], [r[0], id >= 3]);
        c.point.forEach((x, i) => close(x, r[1 + i], 1e-12, "link point"));
    });
    const moved = t.rimViolations(frame, stateFrom(t.nodes(), rows(id, 10)));
    linkRows(id, 4).forEach((r, k) => r.forEach((x, i) => close(moved[k].flat()[i], x, 1e-12, "violation")));
    assert.ok(t.rimViolations(frame).every(([gap]) => Math.hypot(...gap) < 1e-12));
    const reactions = linkRows(id, 6).map(r => ({ force: r.slice(0, 3), moment: r.slice(3) }));
    const total = t.rimForce(reactions, frame, 0.1);
    // The archived reactions were reported about the spindle.
    const spindle = add(total.moment, cross(sub(total.point, frame.position), total.force));
    [...total.point, ...total.force, ...spindle]
        .forEach((x, i) => close(x, linkRows(id, 5)[0][i], 1e-10, "tire force"));
    assert.throws(() => t.rimForce(reactions.slice(1), frame), RangeError);
    // A refused tire keeps the mesh.
    const kept = t.nodes().length;
    assert.equal(t.assemble(frame, { contact: { size: -1 } }), null);
    for (const family of [-1, 15, 16])
        assert.equal(t.assemble(frame, { contact: { family } }), null);
    assert.equal(t.nodes().length, kept);
    const bare = t.assemble(frame, { pressure: null, contact: null, rim: false });
    assert.deepEqual([bare.pressure, bare.contact, bare.rim], [null, null, []]);
}
// Signed wheel offsets, node rates and force moment arms after #406 and #533.
const mounts = (await readFile(new URL("tire-fea-mounts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(mounts.length, 1658);
const mountRows = (id, record) => mounts.filter(r => r[0] === id && r[1] === record);
const rotate = (q, v) => {
    const axis = q.slice(1);
    return add(v, scale(cross(axis, add(scale(v, q[0]), cross(axis, v))), 2));
};
const vectorError = (a, b) => Math.hypot(...sub(a, b));
const rigidSpeed = (frame, point) => add(frame.velocity, cross(frame.angularVelocity, sub(point, frame.position)));
for (let id = 0; id < 5; id++) {
    const t = await tire(id);
    const f = rows(id, 11)[0][1];
    const frame = { position: f.slice(0, 3), rotation: f.slice(3, 7), velocity: f.slice(7, 10), angularVelocity: f.slice(10) };
    let worst = 0;
    for (const [record, offset] of [[7, 0.1], [8, -0.1], [9, 0]]) {
        const a = t.assemble(frame, { offset });
        const nodes = t.nodes();
        const reference = mountRows(id, record);
        assert.equal(nodes.length, reference.length);
        for (const row of reference) {
            const n = nodes[row[2]];
            const point = Array.from(n.slice(1, 4));
            const velocity = n.slice(14, 17);
            const rate = n[0] === 2 ? n.slice(23, 26) : n.slice(17, 20);
            worst = Math.max(worst, vectorError(point, row.slice(3, 6)), vectorError(velocity, row.slice(6, 9)),
                vectorError(rate, row.slice(9)));
            assert.ok(vectorError(velocity, rigidSpeed(frame, point)) < 1e-12, `tire ${id}, node ${row[2]}`);
        }
        assert.ok(worst < 1e-12, `tire ${id}, offset ${offset}, error ${worst}`);
        assert.ok(t.rimViolations(frame).every(errors => errors.every(v => Math.hypot(...v) < 1e-12)));
        if (record === 7) {
            const anchors = mountRows(id, 3);
            assert.equal(a.rim.length, anchors.length);
            for (const row of anchors) {
                const c = a.rim[row[2]];
                assert.equal(c.node, row[3]);
                assert.ok(vectorError(c.point, row.slice(4, 7)) < 1e-12);
            }
            const mp = t.mass(true, frame, offset);
            const expected = mountRows(id, 10)[0].slice(3);
            const properties = [mp.mass, ...mp.com, ...mp.inertia];
            assert.equal(properties.length, expected.length);
            properties.forEach((x, i) => close(x, expected[i], 1e-12 * Math.max(1, mp.mass), "wheel mass properties"));
            const dx = rotate(frame.rotation, [0, offset, 0]);
            const old = linkRows(id, 5)[0];
            const now = mountRows(id, 5)[0].slice(3);
            const force = old.slice(3, 6);
            assert.ok(vectorError(now.slice(0, 3), add(frame.position, dx)) < 1e-12);
            assert.ok(vectorError(now.slice(3, 6), force) < 1e-10);
            assert.ok(vectorError(now.slice(6), old.slice(6)) < 1e-10);
            // Translate the C++ fixed-link axes to the port's node frames for the same physical reactions.
            const reactions = linkRows(id, 6).map((row, k) => {
                const { fixed, rotation } = a.rim[k];
                const inverse = [rotation[0], ...scale(rotation.slice(1), -1)];
                const local = v => fixed ? rotate(inverse, rotate(anchors[k].slice(7, 11), v)) : v;
                return { force: local(row.slice(0, 3)), moment: local(row.slice(3)) };
            });
            const total = t.rimForce(reactions, frame, offset);
            assert.ok(vectorError(total.force, now.slice(3, 6)) < 1e-10);
            assert.ok(vectorError(total.moment, now.slice(6)) < 1e-10);
        }
    }
    console.log(`mount ${id} max node state error ${worst}`);
    if (id !== 2 && id !== 4) continue;
    for (const [translation, spin] of [[0, 0], [1, 0], [0, 1], [0, -1], [1, 1]]) {
        const moving = { ...frame, velocity: scale(frame.velocity, translation), angularVelocity: scale(frame.angularVelocity, spin) };
        assert.equal(t.build(moving), 30);
        for (const n of t.nodes()) {
            const point = Array.from(n.slice(1, 4));
            assert.ok(vectorError(n.slice(14, 17), rigidSpeed(moving, point)) < 1e-12);
            if (n[0] === 2) {
                assert.ok(vectorError(rotate(n.slice(10, 14), n.slice(23, 26)), moving.angularVelocity) < 1e-12);
            } else {
                assert.ok(vectorError(n.slice(17, 20), cross(moving.angularVelocity, n.slice(4, 7))) < 1e-12);
            }
        }
    }
}
console.log("tire_fea.mjs: ok");

// GetContactMaterial fields recorded by src/tests/rust/tire-fea-links.sh.
// The presets use the ANCF4 file constants, except for the lumped tire
// whose constructor creates the same default SMC material as tire 2.
for (const [id, reference] of [[0,0],[1,1],[2,2],[3,3],[4,4],[5,0],[6,0],[7,2],[8,0]]) {
    const m = (await tire(id)).contactMaterial();
    assert.deepEqual([m.slidingFriction, m.restitution, m.youngModulus, m.poissonRatio, m.kn, m.gn, m.kt, m.gt],
        linkRows(reference, 0)[0].slice(8, 16));
}
{
    const lumped = await createFeaTire(module, "hmmwv-ancf4-lumped");
    const m = { ...lumped.contactMaterial(), slidingFriction: 0.25, kt: 12345, adhesionMultDMT: 4 };
    assert.ok(lumped.setContactMaterial(m));
    assert.ok(lumped.setDivisions(5, 1, 1, 2));
    assert.ok(lumped.assemble());
    assert.equal(lumped.setContactMaterial({ ...m, poissonRatio: 0.5 }), false);
    assert.equal(lumped.setContactMaterial({ ...m, kn: 1e100 }), false);
    assert.throws(() => lumped.setContactMaterial({ ...m, kn: NaN }));
    assert.deepEqual(lumped.contactMaterial(), m);
    assert.ok(lumped.nodes().length);
}

{
    const t = await tire(9);
    assert.throws(() => t.addVisualizationAssets());
    assert.ok(t.build());
    assert.equal(t.addVisualizationAssets(false), 0);
    assert.deepEqual(t.visualShapes(), []);
    assert.equal(t.addVisualizationAssets(), 1);
    assert.deepEqual(t.visualShapes(), [{ data: "speed", smooth: true, shrink: 0, undeformed: false,
        range: [0, 5], colormap: "Jet", color: [1, 1, 1], shellResolution: 3, wireframe: false }]);
    t.removeVisualizationAssets();
    assert.deepEqual(t.visualShapes(), []);
    assert.equal(t.addVisualShapeFea({ data: "speedX", shellResolution: 4, wireframe: true }), 0);
    assert.equal(t.addVisualShapeFea({ data: "speedY" }), 1);
    for (let i = 0; i < 2; i++) {
        assert.equal(t.addVisualizationAssets(), 2);
        assert.deepEqual(t.visualShapes().map(s => [s.data, s.shellResolution, s.wireframe]),
            [["speedX", 4, true], ["speedY", 2, false]]);
        assert.ok(t.assemble());
        assert.deepEqual(t.visualShapes(), []);
    }
}
