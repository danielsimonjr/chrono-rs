// The rows of cascade_body.rs through Wasm: bodies of STEP shapes, the mesh and OBJ text of single faces, and bodies of
// extruded profiles, from cascade-body.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createProfileBody, createStepBody, createStepFaces, createSystem, findStepRoot, parseStep } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const files = await Promise.all(["../../data/cascade/assembly.stp", "cascade-lookup-nested.stp"]
    .map(f => readFile(new URL(f, import.meta.url), "utf8")));
const all = (await readFile(new URL("cascade-body.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const rows = kind => all.filter(r => r[0] === kind).map(r => r.slice(1));
const string = codes => String.fromCharCode(...codes);
const memories = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memories.push((result.exports ?? result.instance.exports).memory);
    return result;
};
const close = (a, b, scale = 1) => {
    assert.equal(a.length, b.length);
    return a.reduce((m, x, i) => Math.max(m, Math.abs(x - b[i]) / scale), 0);
};
// The largest relative error of a body row: mass, center (3), XX (3), XY (3) and reference frame (7).
function bodyError(b, r) {
    const { mass, center, inertia: j } = b ?? { mass: 0, center: [0, 0, 0], inertia: [[0, 0, 0], [0, 0, 0], [0, 0, 0]] };
    for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) assert.equal(j[i][k], j[k][i]);
    const { position = [0, 0, 0], rotation = [1, 0, 0, 0] } = b ?? {};
    return Math.max(close([mass], r.slice(0, 1), Math.max(r[0], 1e-300)), close(center, r.slice(1, 4)),
        close([j[0][0], j[1][1], j[2][2], j[0][1], j[0][2], j[1][2]], r.slice(4, 10), Math.max(1e-300, ...r.slice(4, 7))),
        close([...position, ...rotation], r.slice(10, 17)));
}

// Bodies of shapes, by index and by name.
let worst = 0;
const flags = b => [b.visual, b.collision, b.collision].map(m => Number(m !== null));
assert.equal(rows(1).length, 14);
const system = await createSystem(wasm);
for (const r of rows(1)) {
    const options = { density: 7800, visual: r[2] === 1, collide: r[3] === 1 };
    const compiled = await createStepBody(wasm, files[r[0]], r[1], { ...options, compiledQuirks: true });
    worst = Math.max(worst, bodyError(compiled, r.slice(4, 21)));
    assert.deepEqual(flags(compiled), r.slice(21, 24));
    // The documented collision shape does not need a visual one.
    const body = await createStepBody(wasm, files[r[0]], r[1], options);
    assert.deepEqual(flags(body), [r[2], r[3], r[3]]);
    const mesh = body.collision ?? body.visual;
    if (mesh) {
        assert.ok(mesh.closed);
        assert.ok(Math.abs(mesh.signedVolume * 7800 / body.mass - 1) < 0.05);
    }
    const i = system.addReferenceBody(body);
    assert.ok(close(system.referenceFrame(i).position, body.position) < 1e-12);
}
for (let k = 0; k < rows(2).length; k += 2) {
    const name = string(rows(2)[k].slice(1)), r = rows(2)[k + 1].slice(1);
    const body = await createStepBody(wasm, files[0], name, { density: 1000, collide: true, compiledQuirks: true });
    assert.equal(body !== null, r[0] === 1, name);
    if (body) {
        worst = Math.max(worst, bodyError(body, r.slice(1, 18)));
        assert.deepEqual(flags(body), r.slice(18, 21));
    }
}
assert.ok(worst < 5e-12, `${worst}`);
for (const density of [0, -1, NaN, Infinity]) await assert.rejects(createStepBody(wasm, files[0], 0, { density }), RangeError);
for (const shape of [3, -1, 0.5]) await assert.rejects(createStepBody(wasm, files[0], shape), RangeError);
await assert.rejects(createStepBody(wasm, "no STEP", 0), RangeError);
await assert.rejects(createStepBody(wasm, files[0], 0, { visual: { angular: 0 } }), RangeError);
const bad = { mass: 1, inertia: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] };
for (const change of [{ mass: 0 }, { mass: NaN }, { inertia: [[1, 0.5, 0], [0, 1, 0], [0, 0, 1]] }, { rotation: [0, 0, 0, 0] },
    { center: [NaN, 0, 0] }]) assert.throws(() => system.addReferenceBody({ ...bad, ...change }), RangeError);

// GetRootShape counts the free shapes from 1.
const roots = (await parseStep(wasm, files[0], { tree: true })).flatMap((s, i) => s.parent === null ? [i] : []);
for (const [k, i] of roots.entries()) assert.equal(await findStepRoot(wasm, files[0], k + 1), i);
assert.equal(await findStepRoot(wasm, files[0], roots.length + 1), null);
await assert.rejects(findStepRoot(wasm, files[0], 0), RangeError);
await assert.rejects(findStepRoot(wasm, "no STEP"), RangeError);

// The faces: sums against the C++ mesh within the deflection, and the corners of the flat faces.
const triples = v => Array.from({ length: v.length / 3 }, (_, i) => Array.from(v.slice(3 * i, 3 * i + 3)));
const sub = (a, b) => a.map((x, i) => x - b[i]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const sameSet = (a, b) => {
    assert.equal(a.length, b.length);
    const far = (list, other) => Math.max(...list.map(x => Math.min(...other.map(y => close(x, y)))));
    return Math.max(far(a, b), far(b, a));
};
const meshes = new Map();
const facesOf = async (s, deflection, compiledQuirks = true) => {
    const key = `${s} ${deflection} ${compiledQuirks}`;
    if (!meshes.has(key)) meshes.set(key, await createStepFaces(wasm, files[0], s, { deflection, world: true, compiledQuirks }));
    return meshes.get(key);
};
const measured = [0, 0, 0];
for (const r of rows(3)) {
    const [s, k, d] = r, f = (await facesOf(s, d)).face(k), v = triples(f.positions);
    let area = 0;
    const center = [0, 0, 0], vector = [0, 0, 0];
    for (const t of triples(f.indices)) {
        const p = t.map(i => v[i]), n = cross(sub(p[1], p[0]), sub(p[2], p[0])).map(x => x / 2), a = Math.hypot(...n);
        area += a;
        for (let i = 0; i < 3; i++) {
            center[i] += a * (p[0][i] + p[1][i] + p[2][i]) / 3;
            vector[i] += n[i];
        }
    }
    // Two meshes within the deflection of a face differ by at most a strip of that width along its boundary.
    const edges = new Set(triples(f.indices).flatMap(([a, b, c]) => [`${a} ${b}`, `${b} ${c}`, `${c} ${a}`]));
    let scale = 0;
    for (const e of edges) {
        const [a, b] = e.split(" ");
        if (!edges.has(`${b} ${a}`)) scale += d * Math.hypot(...sub(v[a], v[b]));
    }
    measured[0] = Math.max(measured[0], Math.abs(area - r[5]) / scale);
    measured[1] = Math.max(measured[1], Math.hypot(...sub(center.map(x => x / area), r.slice(6, 9))) / d);
    measured[2] = Math.max(measured[2], Math.hypot(...sub(vector, r.slice(9, 12))) / scale);
}
assert.ok(measured.every((x, i) => x < [0.5, 1, 0.5][i]), `${measured}`);
const groups = Map.groupBy(rows(4), r => `${r[0]} ${r[1]}`);
let corners = 0, turned = 0;
for (const group of groups.values()) {
    const [s, k] = group[0], expected = group.map(r => r.slice(3));
    const points = async quirks => {
        const f = (await facesOf(s, 0.01, quirks)).face(k), n = triples(f.normals);
        return triples(f.positions).map((p, i) => [...p, ...n[i]]);
    };
    corners = Math.max(corners, sameSet(await points(true), expected));
    turned += sameSet(await points(false), expected) > 0.01;
}
assert.ok(corners < 1e-7 && turned > 0, `${corners} ${turned}`);
for (const r of rows(5)) {
    const faces = await facesOf(r[0], 0.01), text = string(r.slice(2)), own = faces.wavefront();
    const start = own.indexOf("v ");
    if (r[1] < 0) {
        assert.equal(own.slice(0, start), text);
        continue;
    }
    let skip = 0, count = 0;
    for (let k = 0; k <= r[1]; k++) {
        const f = faces.face(k);
        skip += count;
        count = 2 * f.positions.length / 3 + f.indices.length / 3;
    }
    const lines = own.slice(start).split("\r\n").slice(skip, skip + count), theirs = text.split("\r\n").slice(0, -1);
    assert.equal(lines.length, theirs.length);
    const parse = list => {
        for (const l of list) assert.match(l, /^(vn?( -?\d+\.\d{9}){3}|f (\d+)\/\/\3 (\d+)\/\/\4 (\d+)\/\/\5)$/);
        const n = list.filter(l => l[0] === "v").map(l => l.split(" ").slice(1).map(Number));
        return Array.from({ length: n.length / 2 }, (_, i) => [...n[2 * i], ...n[2 * i + 1]]);
    };
    assert.ok(sameSet(parse(lines), parse(theirs)) < 1e-7);
}
const faces = await facesOf(0, 0.01);
for (const k of [-1, faces.faces, 0.5]) assert.throws(() => faces.face(k), RangeError);
await assert.rejects(createStepFaces(wasm, files[0], 9), RangeError);

// The profiles of cascade-body.sh.
const segments = (points, z, closed = true) => Array.from({ length: points.length - Number(!closed) }, (_, i) =>
    ({ type: "segment", start: [...points[i], z], end: [...points[(i + 1) % points.length], z] }));
const segment = (start, end) => ({ type: "segment", start, end });
const arc = (center, radius, angle1, angle2, counterclockwise = true, rotation = [1, 0, 0, 0]) =>
    ({ type: "arc", center, radius, angle1, angle2, counterclockwise, rotation });
const { PI } = Math, turn = 2 * PI;
const slot = z => [...segments([[-1, -0.5], [1, -0.5]], z, false), arc([1, 0, z], 0.5, -PI / 2, PI / 2),
    segment([1, 0.5, z], [-1, 0.5, z]), arc([-1, 0, z], 0.5, PI / 2, 3 * PI / 2)];
const square = z => segments([[0, 0], [2, 0], [2, 1], [0, 1]], z);
const profile = (wires, holes, thickness, density, deflection, collide) =>
    ({ wires, holes, thickness, density, visual: deflection > 0 && { deflection, angular: 0.3 }, collide });
const one = wire => [profile([wire], [], 0.1, 1000, 0.01, false)];
const cases = [
    [profile([square(0)], [[arc([0.5, 0.5, 0], 0.25, 0, turn)], segments([[1.2, 0.3], [1.8, 0.3], [1.5, 0.8]], 0)], 0.1, 1000, 0.01, true),
        profile([slot(0.5)], [], 0.2, 2000, 0.01, true)],
    one(segments([[0, 0], [0, 1], [2, 1], [2, 0]], 0)),
    [profile([square(0)], [segments([[1.2, 0.3], [1.5, 0.8], [1.8, 0.3]], 0)], 0.1, 1000, 0.01, false)],
    [profile([slot(-1)], [[arc([-1, 0, -1], 0.25, 0, turn)]], 0.3, 500, 0, false), profile([square(1)], [], 0.1, 100, 0, true)],
    [profile([[arc([3, 1, 0], 0.5, 0, turn)]], [], 1, 1000, 0.001, true)],
    [profile([[...segments([[0, 1], [0, 0], [1, 0]], 0, false), arc([0, 0, 0], 1, 0, PI / 2)]], [], 0.5, 1000, 0.01, true),
        profile([[...segments([[0, 0], [2, 0], [2, 1], [1.5, 1]], 0, false), arc([1, 1, 0], 0.5, 0, -PI, false),
            segment([0.5, 1, 0], [0, 1, 0]), segment([0, 1, 0], [0, 0, 0])]], [], 0.5, 1000, 0.01, true)],
    [profile([square(0), segments([[3, 0], [4, 0], [4, 1], [3, 1]], 0)], [], 0.1, 1000, 0.01, true)],
    one(segments([[0, 0], [2, 0], [2, 1]], 0, false)),
    one([segment([0, 0, 0], [1, 0, 1])]),
    one([arc([0, 0, 0], 1, 0, turn, true, [Math.cos(0.05), Math.sin(0.05), 0, 0])]),
    one([segment([0, 1, 0], [0, -1, 0]), arc([0, 0, 0], 1, 0, PI, true, [Math.cos(PI / 4), 0, 0, -Math.sin(PI / 4)])]),
    [profile([square(0)], [], -0.1, 1000, 0.01, true)],
    one([segment([0, 0, 0], [2, 0, 0]), segment([2, 1, 0], [0, 0, 0])]),
];
let profiles = 0, shapes = 0, checked = 0, body;
const notClosed = { name: "RangeError", message: "Error! ChBodyEasyCascadeProfile: profile is not closed." };
for (const r of rows(6)) {
    const [c, step, error] = r;
    if (step === 0) body = await createProfileBody(wasm, { compiledQuirks: true });
    const run = () => step < cases[c].length ? body.addProfile(cases[c][step]) : body.clearProfiles();
    // The C++ makes a broken body of an open path, which the documentation refuses.
    if (c === 7 || c === 12) {
        assert.throws(run, notClosed);
        continue;
    }
    if (error) {
        assert.throws(run, { name: "RangeError", message: string(rows(7).find(m => m[0] === c).slice(2)) });
        assert.equal(body.profileCount(), 0);
        assert.equal(body.properties(), null);
        continue;
    }
    run();
    checked++;
    profiles = Math.max(profiles, bodyError(body.properties(), r.slice(3, 20)));
    const visuals = body.visuals(), collisions = body.collisions();
    let at = 20;
    assert.equal(visuals.length, r[at++]);
    for (const mesh of visuals) {
        assert.ok(mesh.closed);
        // The mesh of the C++ is broken when a hole is clockwise.
        if (c !== 2) shapes = Math.max(shapes, Math.abs(mesh.area - r[at + 2]), Math.abs(mesh.signedVolume - r[at + 3]));
        at += 4;
    }
    assert.equal(collisions.length, r[at++]);
    for (const shape of collisions) {
        assert.ok(close([shape.sweepRadius, ...shape.position, ...shape.rotation], r.slice(at, at + 8)) < 1e-15);
        at += 8;
    }
    assert.equal(Number(body.isCollisionEnabled()), r[at++]);
    assert.equal(at, r.length);
}
assert.equal(checked, 12);
assert.ok(profiles < 2.5e-13 && shapes < 0.03, `${profiles} ${shapes}`);

// The documented results: each change replaces the shapes, a hole removes material in both directions, the rotation of an
// arc counts and a downward extrusion has a positive sweep radius.
body = await createProfileBody(wasm);
for (const p of cases[0]) body.addProfile(p);
assert.deepEqual([body.visuals().length, body.collisions().length], [2, 4]);
assert.deepEqual(body.collisions()[3].pieces.map(p => p.type), ["segment", "arc", "segment", "arc"]);
assert.deepEqual(body.collisions()[1].pieces[0].center, [0.5, 0.5, 0]);
const record = body.properties(), id = system.addReferenceBody({ ...record, position: [1, 2, 3], fixed: true });
assert.ok(close(system.state(id).position, record.center.map((x, i) => x + i + 1)) < 1e-15);
body.replaceProfile(1, cases[0][0]);
const twice = body.properties();
assert.ok(Math.abs(twice.mass - 200 * (2 - PI / 16 - 0.15)) < 1e-9);
assert.throws(() => body.replaceProfile(2, cases[0][0]), RangeError);
assert.throws(() => body.replaceProfile(0, cases[7][0]), notClosed);
assert.deepEqual(body.properties(), twice);
body.clearProfiles();
assert.deepEqual([body.visuals(), body.collisions(), body.properties(), body.isCollisionEnabled()], [[], [], null, false]);
const single = async p => {
    const made = await createProfileBody(wasm);
    made.addProfile(p);
    return made;
};
assert.ok(Math.abs((await single(cases[2][0])).properties().mass - 185) < 1e-10);
assert.ok(Math.abs((await single(cases[10][0])).properties().mass - 50 * PI) < 1e-10);
assert.ok(Math.abs((await single(cases[11][0])).collisions()[0].sweepRadius - 0.099) < 1e-15);

// Refused profiles change nothing.
body.addProfile(cases[0][0]);
const before = body.properties(), hole = (x, y, z = 0) => [arc([x, y, z], 0.25, 0, turn)];
const spline = [{ type: "bspline", degree: 1, points: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 0]] }];
for (const change of [{ thickness: 0 }, { thickness: NaN }, { thickness: 1e308 }, { density: 0 }, { density: -1 }, { density: Infinity }, { thickness: 100, density: 1e308 },
    { wires: [] }, { wires: [segments([[0, 0], [2, 1], [2, 0], [0, 1]], 0)] }, { holes: [hole(5, 0.5)] }, { holes: [hole(0, 0.5)] },
    { holes: [hole(0.5, 0.5), hole(0.7, 0.5)] }, { wires: [square(0), hole(0.5, 0.5)] }, { holes: [hole(0.5, 0.5, 0.1)] },
    { wires: [spline] }]) {
    assert.throws(() => body.addProfile({ ...cases[0][0], ...change }), RangeError);
    assert.deepEqual([body.profileCount(), body.properties()], [1, before]);
}

// An angular deflection of half a turn: the mesh of a disk of radius 0.5 and thickness 0.1 is an equilateral prism.
const coarse = await createProfileBody(wasm);
coarse.addProfile({ ...profile([[arc([0, 0, 0], 0.5, 0, turn)]], [], 0.1, 1000, 0, false), visual: { deflection: 10, angular: PI } });
const [prism] = coarse.visuals();
assert.ok(prism.closed && Math.abs(prism.signedVolume - 0.75 * Math.sqrt(3) * 0.25 * 0.1) < 1e-15, `${prism.signedVolume}`);

// The limits, and the memory after the largest input.
const ring = n => Array.from({ length: n }, (_, i) => [Math.cos(turn * i / n), Math.sin(turn * i / n)]);
assert.throws(() => body.addProfile(profile([segments(ring(4097), 0)], [], 1, 1, 0, true)), RangeError);
const full = await createProfileBody(wasm, { compiledQuirks: true }), memory = memories.at(-1);
const large = profile([segments(ring(4096), 0)], [], 1, 1, 0.01, true);
full.addProfile(large);
assert.ok(Math.abs(full.properties().mass - PI) < 1e-5);
let count = 1;
try {
    for (;; count++) full.addProfile(large);
} catch (e) {
    assert.ok(e instanceof RangeError);
}
assert.equal(full.profileCount(), count);
full.visuals();
full.collisions();
const mebibytes = memory.buffer.byteLength / 2 ** 20;
assert.ok(mebibytes < 96, `${mebibytes} MiB`);
console.log(`cascade bodies: shapes ${worst.toExponential(1)}, faces ${measured.map(x => x.toFixed(3))}, corners ${corners.toExponential(1)}, profiles ${profiles.toExponential(1)}, meshes ${shapes.toExponential(1)}, ${count} large profiles, ${mebibytes.toFixed(1)} MiB`);
