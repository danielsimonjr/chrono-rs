// Meshes of a system through WebAssembly: the tables of system_mesh.rs (fea-mixed-step.csv and fea-mixed-mate.csv of
// src/tests/rust/fea-mixed-step.sh, with the rigid body in the system) and of system_mesh_beam.rs (system-mesh-beam.csv of
// src/tests/rust/system-mesh-beam.sh), the calls of the mesh list, and the state after rejected calls.
// Tolerances as in the two native replays, where the bounds of the cable scenes are explained.
import assert from "node:assert/strict";
import { pathToFileURL } from "node:url";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const kindNames = ["xyz", "xyzD", "xyzDD", "xyzrot"];
const sizes = [[3, 3], [6, 6], [9, 9], [7, 6], [7, 6]];
const turn = ([w, x, y, z], v, sign = 1) => {
    const [a, b, c] = [sign * x, sign * y, sign * z];
    const cross = (p, q) => [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]];
    const t = cross([a, b, c], v).map(k => 2 * k);
    const u = cross([a, b, c], t);
    return v.map((k, i) => k + w * t[i] + u[i]);
};
const world = () => createSystem(module, [0, 0, -9.81]);
const largest = (error, got, expected) => {
    assert.equal(got.length, expected.length);
    return got.reduce((e, a, i) => Math.max(e, Math.abs(a - expected[i])), error);
};

// The mixed mesh whose rigid body is a body of the system.
for (const name of ["fea-mixed-step.csv", "fea-mixed-mate.csv"]) {
    const rows = await table(name);
    const nodes = rows.filter(r => r[0] === 1);
    const w = await world();
    const b = nodes[0];
    const body = w.addBody({ mass: 1, position: b.slice(4, 7), inertia: [0.02, 0.03, 0.04],
        inertiaXY: [0.002, -0.001, 0.0015] });
    w.setReferenceToWorld(body, { position: b.slice(4, 7), orientation: b.slice(7, 11) });
    w.setVelocity(body, b.slice(11, 14));
    w.setAngularVelocity(body, turn(b.slice(7, 11), b.slice(14, 17)));
    const mesh = w.addMesh(m => {
        m.setCompiledQuirks(true);
        for (const r of nodes) {
            const [np, nv] = sizes[r[2]];
            const kind = r[1] === 0 ? "xyzrot" : kindNames[r[2]];
            m.addNode(kind, { x: r.slice(4, 4 + np), v: r.slice(4 + np, 4 + np + nv) }, r[1] === 0 || r[3] === 1);
        }
        m.setLoad(19, [0, 0, -0.5], [0.01, 0, 0]);
        m.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
        m.addShellAncf([5, 6, 7, 8], { lengthX: 0.3, lengthY: 0.3, alpha: 0.01,
            layers: [{ thickness: 0.01, angle: 0, density: 500, young: 1e6, poisson: 0.3 }] });
        m.addShell3833([9, 10, 11, 12, 13, 14, 15, 16], { alpha: 0.01,
            layers: [{ thickness: 0.02, angle: 0, density: 500, young: 5e7, poisson: 0.3 }] });
        m.addReissner([17, 18, 19, 20], { compiledQuirks: true, layers: [{ thickness: 0.01, density: 500, young: 1e6,
            poisson: 0.3, shearFactor: 1, torqueFactor: 0.1, damping: 0.01 }] });
    });
    const kinds = [["frame", 4], ["frame", 5], ["slope", 5], ["frame", 8], ["slope", 8], ["frame", 14]];
    if (name === "fea-mixed-mate.csv") kinds.push(["mate", 17], ["mate", 18]);
    const links = kinds.map(([kind, node]) => w.addMeshLink(kind, mesh, node, body));
    let [state, force, samples] = [0, 0, 0];
    for (const r of rows.filter(r => r[0] === 2)) {
        w.step(1e-3);
        let k = 3;
        for (const n of nodes) {
            const [np, nv] = sizes[n[2]];
            let values;
            if (n[1] === 0) {
                const s = w.state(body), f = w.referenceFrame(body);
                values = [...f.position, ...f.orientation, ...s.velocity,
                    ...turn(f.orientation, s.angularVelocity, -1)];
            } else {
                const { x, v } = w.mesh(mesh).node(n[1], kindNames[n[2]]);
                values = [...x, ...v];
            }
            state = largest(state, values, r.slice(k, k + np + nv));
            samples += np + nv;
            k += np + nv;
        }
        for (const [i] of kinds.slice(0, 6).entries()) {
            if (kinds[i][0] === "frame") {
                force = largest(force, w.meshLinkReaction(links[i]), r.slice(k, k + 3));
                samples += 3;
            }
            k += 3;
        }
    }
    console.log(`${name}: ${samples} samples, largest state error ${state}, force error ${force}`);
    assert.ok(samples > 0 && state < 1e-9, `state error ${state}`);
    assert.ok(force < 1e-9, `force error ${force}`);
}

// Beams on moving bodies, each step from the reference state of the row before it.
const reference = process.env.CHRONO_MESH_REFERENCE;
const beams = await table(reference === undefined ? "system-mesh-beam.csv" : pathToFileURL(reference));
assert.equal(beams.length, 63);
const failures = [];
const parts = (row, scene, object) => {
    const [np, nv] = object === 0 || scene === 1 ? [7, 6] : [6, 6];
    const at = object === 0 ? 5 : 24 + (object - 1) * (np + 2 * nv);
    return [row.slice(at, at + np), row.slice(at + np, at + np + nv), row.slice(at + np + nv, at + np + 2 * nv)];
};
const setBody = (w, body, row, scene) => {
    const [x, v] = parts(row, scene, 0);
    w.setPosition(body, x.slice(0, 3));
    w.setOrientation(body, x.slice(3));
    w.setVelocity(body, v.slice(0, 3));
    w.setAngularVelocity(body, turn(x.slice(3), v.slice(3)));
};
for (const scene of [0, 1, 2]) {
    const rows = beams.filter(r => r[0] === scene);
    assert.deepEqual(rows.map(r => r[1]), Array.from({ length: 21 }, (_, i) => i));
    for (const row of rows) {
        assert.equal(row.length, scene === 1 ? 100 : 96);
        assert.ok(row.every(Number.isFinite));
    }
    const kind = scene === 1 ? "xyzrot" : "xyzD";
    const w = await world();
    const body = w.addBody({ mass: 5, inertia: [0.2, 0.3, 0.4] });
    setBody(w, body, rows[0], scene);
    const mesh = w.addMesh(m => {
        m.setCompiledQuirks(true);
        for (let n = 1; n <= 4; n++) {
            const [x, v] = parts(rows[0], scene, n);
            m.addNode(kind, { x, v }, scene === 2 && n === 1);
        }
        for (let n = 0; n < 3; n++) {
            if (scene === 1) {
                m.addEulerBeam([n, n + 1], { widthY: 0.02, widthZ: 0.03, density: 1000, young: 1e8, shear: 4e7,
                    alpha: 0.05, beta: 0.002 });
            } else {
                m.addCable([n, n + 1], { diameter: 0.02, density: 1000, young: 1e8, alpha: 0.002 });
            }
        }
    });
    const links = [["frame", "slope"], ["mate"], ["frame"]][scene]
        .map(k => w.addMeshLink(k, mesh, scene === 2 ? 3 : 0, body));
    const nodes = w.mesh(mesh);
    const peaks = [0, 0, 0, 0];
    const errors = [0, 0, 0, 0];
    let samples = 0;
    for (let step = 1; step <= 20; step++) {
        const observe = (level, actual, expected) => {
            assert.equal(actual.length, expected.length);
            const next = largest(errors[level], actual, expected);
            assert.ok(Number.isFinite(next));
            if (next > errors[level]) peaks[level] = step;
            errors[level] = next;
        };
        const [from, to] = [rows[step - 1], rows[step]];
        setBody(w, body, from, scene);
        for (let n = 0; n < 4; n++) {
            const [x, v, a] = parts(from, scene, n + 1);
            nodes.setNodeState(n, { x, v, a });
        }
        w.step(1e-3);
        const s = w.state(body);
        const local = v => turn(s.orientation, v, -1);
        const states = [[[...s.position, ...s.orientation], [...s.velocity, ...local(s.angularVelocity)],
            [...w.acceleration(body), ...local(w.angularAcceleration(body))]]];
        for (let n = 0; n < 4; n++) {
            const { x, v } = nodes.node(n, kind);
            states.push([x, v, nodes.nodeAcceleration(n)]);
        }
        states.forEach((got, object) => parts(to, scene, object).forEach((expected, level) => {
            observe(level, got[level], expected);
            samples += expected.length;
        }));
        if (scene !== 1) {
            observe(3, w.meshLinkReaction(links[0]), to.slice(2, 5));
            samples += 3;
        }
    }
    assert.equal(samples, scene === 1 ? 1900 : 1880);
    console.log(`system-mesh-beam.csv scene ${scene}: ${samples} samples, position, velocity, acceleration, force ${errors}, peak steps ${peaks}`);
    const bounds = scene === 1 ? [3e-15, 2.5e-12, 2.5e-9, 1e-6] : [1e-9, 5e-7, 5e-4, 1e-5];
    if (errors.some((e, i) => e >= bounds[i])) failures.push({ scene, errors });
}
assert.deepEqual(failures, []);

// The mesh list, and calls that the system rejects.
{
    const w = await world();
    const body = w.addBody({ mass: 5, inertia: [0.2, 0.3, 0.4] });
    const build = m => {
        m.addNode("xyzD", { x: [0, 0, 0, 1, 0, 0], v: [0, 0, 0, 0, 0, 0] });
        m.addNode("xyzD", { x: [0.5, 0, 0, 1, 0, 0], v: [0, 0, 0, 0, 0, 0] });
        m.addCable([0, 1], { diameter: 0.02, density: 1000, young: 1e8 });
    };
    const [a, b] = [w.addMesh(build), w.addMesh(build)];
    assert.deepEqual(w.meshIds(), [a, b]);
    w.setMeshName(b, "rope");
    assert.equal(w.searchMesh("rope"), b);
    assert.equal(w.searchMesh("none"), null);
    assert.equal(w.meshAutomaticGravity(a), true);
    w.setMeshAutomaticGravity(a, false);
    const link = w.addMeshLink("frame", b, 0, body);
    const before = w.mesh(b).node(1, "xyzD");
    assert.throws(() => w.mesh(b).setNodeState(1, { x: [0, 0, NaN, 1, 0, 0], v: [0, 0, 0, 0, 0, 0], a: [0, 0, 0, 0, 0, 0] }));
    assert.throws(() => w.mesh(b).setNodeState(1, { x: [0, 0, 0], v: [0, 0, 0], a: [0, 0, 0] }));
    assert.deepEqual(w.mesh(b).node(1, "xyzD"), before);
    assert.throws(() => w.addMeshLink("mate", b, 0, body));
    assert.throws(() => w.addMeshLink("frame", b, 2, body));
    assert.throws(() => w.addMeshLink("frame", 7, 0, body));
    assert.throws(() => w.addMeshLink("frame", b, 0, body + 1));
    assert.throws(() => w.addMeshLink("frame", b, 0, body, [0, NaN, 0]));
    assert.throws(() => w.removeMesh(b), "a link uses the mesh");
    assert.throws(() => w.mesh(9));
    assert.throws(() => w.meshLinkReaction(link + 1));
    assert.throws(() => w.addMesh(m => m.addCable([0, 1], { diameter: 0.02, density: 1000, young: 1e8 })));
    assert.deepEqual(w.meshIds(), [a, b]);
    // The mesh without gravity stays; the other one falls with its body.
    for (let i = 0; i < 100; i++) w.step(1e-3);
    assert.ok(Math.abs(w.mesh(a).node(1, "xyzD").x[2]) < 1e-12);
    assert.ok(Math.abs(w.mesh(b).node(1, "xyzD").v[2] + 0.981) < 1e-9);
    w.removeMesh(a);
    assert.deepEqual(w.meshIds(), [b]);
    const item = { kind: "meshLink", index: link };
    assert.deepEqual(w.links(), [item]);
    assert.equal(w.itemCounts().links, 1);
    w.setItemName(item, "hook");
    assert.deepEqual(w.searchLink("hook"), item);
    w.removeItem(item);
    assert.throws(() => w.removeItem(item));
    assert.throws(() => w.meshLinkReaction(link));
    assert.deepEqual(w.links(), []);
    const added = w.add("link", "addMeshLink", "frame", b, 0, body);
    assert.deepEqual(added, { kind: "meshLink", index: link + 1 });
    w.removeAllLinks();
    assert.equal(w.itemCounts().links, 0);
    assert.equal(w.removeAllMeshes(), 1);
    assert.deepEqual(w.meshIds(), []);
    w.step(1e-3);
}

// The largest meshes of one system: two grids of 32 x 16 ANCF 3423 shells (1024 elements and layers together, the limit),
// each held by a link to a body, step below 96 MiB. One shell more is refused and leaves the system as it was.
{
    const w = await world();
    const bodies = [0, 1].map(k => w.addBody({ mass: 5, position: [0, 0, k], inertia: [0.2, 0.3, 0.4] }));
    const layers = [{ thickness: 0.01, angle: 0, density: 500, young: 1e7, poisson: 0.3 }];
    const grid = (m, nx, ny, z) => {
        for (let j = 0; j <= ny; j++) {
            for (let i = 0; i <= nx; i++) {
                m.addNode("xyzD", { x: [0.05 * i, 0.05 * j, z, 0, 0, 1], v: [0, 0, 0, 0, 0, 0] });
            }
        }
        for (let j = 0; j < ny; j++) {
            for (let i = 0; i < nx; i++) {
                const a = j * (nx + 1) + i;
                m.addShellAncf([a, a + 1, a + nx + 2, a + nx + 1], { lengthX: 0.05, lengthY: 0.05, layers });
            }
        }
    };
    const meshes = [0, 1].map(k => w.addMesh(m => grid(m, 32, 16, k)));
    meshes.forEach((mesh, k) => w.addMeshLink("frame", mesh, 0, bodies[k]));
    const start = performance.now();
    w.step(1e-3);
    const last = 33 * 17 - 1;
    const before = w.mesh(meshes[1]).node(last, "xyzD");
    console.log(`2 x 512 ANCF 3423 shells in a system: ${(performance.now() - start).toFixed(0)} ms, memory ${w.memoryBytes()} bytes`);
    assert.ok(w.memoryBytes() < 96 * 2 ** 20, `memory ${w.memoryBytes()}`);
    assert.ok(Math.abs(before.v[2] + 9.81e-3) < 1e-9, `${before.v[2]}`);
    assert.throws(() => w.addMesh(m => grid(m, 1, 1, 2)));
    assert.deepEqual(w.meshIds(), meshes);
    assert.deepEqual(w.mesh(meshes[1]).node(last, "xyzD"), before);
    w.step(1e-3);
    assert.ok(w.memoryBytes() < 96 * 2 ** 20, `memory ${w.memoryBytes()}`);
}

// The densest accepted matrix: a grid of ANCF 3833 shells held by a body. The largest grid that steps and the first one
// that the budget of the joined matrix refuses both stay below 96 MiB, and the refused step leaves the mesh as it was.
{
    const layers = [{ thickness: 0.002, angle: 0, density: 500, young: 5e7, poisson: 0.3 }];
    const run = async (nx, ny) => {
        const w = await world();
        const body = w.addBody({ mass: 5, inertia: [0.2, 0.3, 0.4] });
        const id = new Map();
        const mesh = w.addMesh(m => {
            for (let i = 0; i <= 2 * nx; i++) {
                for (let j = 0; j <= 2 * ny; j++) {
                    if (i % 2 === 0 || j % 2 === 0) {
                        id.set(`${i},${j}`, m.addNode("xyzDD", { x: [0.05 * i, 0.05 * j, 0, 0, 0, 1, 0, 0, 0],
                            v: new Array(9).fill(0) }, i === 0 && j > 0));
                    }
                }
            }
            for (let a = 0; a < nx; a++) {
                for (let b = 0; b < ny; b++) {
                    const [i, j] = [2 * a, 2 * b];
                    const at = [[i, j], [i + 2, j], [i + 2, j + 2], [i, j + 2], [i + 1, j], [i + 2, j + 1], [i + 1, j + 2], [i, j + 1]];
                    m.addShell3833(at.map(([p, q]) => id.get(`${p},${q}`)), { alpha: 0.01, layers });
                }
            }
        });
        w.addMeshLink("frame", mesh, id.get("0,0"), body);
        // The second joint repeats the rows of the first: the solver then holds the matrix twice.
        const other = w.addBody({ mass: 1, position: [0, 0, -1], inertia: [0.1, 0.1, 0.1] });
        for (let k = 0; k < 2; k++) w.addSpherical(body, other, [0, 0, -0.5]);
        const corner = id.get(`${2 * nx},${2 * ny}`);
        const before = w.mesh(mesh).node(corner, "xyzDD");
        let stepped = true;
        try {
            w.step(1e-3);
        } catch (error) {
            assert.match(error.message, /too large/);
            stepped = false;
        }
        const after = w.mesh(mesh).node(corner, "xyzDD");
        if (stepped) assert.ok(after.x[2] < 0);
        else assert.deepEqual(after, before);
        console.log(`${nx} x ${ny} ANCF 3833 shells on a body: ${stepped ? "stepped" : "refused"}, memory ${w.memoryBytes()} bytes`);
        assert.ok(w.memoryBytes() < 96 * 2 ** 20, `memory ${w.memoryBytes()}`);
        return stepped;
    };
    const [LARGEST, REFUSED] = [[13, 13], [14, 13]];
    assert.ok(await run(...LARGEST));
    assert.ok(!await run(...REFUSED));
}

// The state functions reach a mesh of the system: a tetrahedron beside a body, with the calls that use other calls.
{
    const w = await world();
    w.addBody({ mass: 1, inertia: [0.1, 0.1, 0.1] });
    const mesh = w.addMesh(m => {
        for (const x of [[0, 0, 3], [0.5, 0, 3], [0, 0.5, 3], [0, 0, 3.5]]) m.addNode("xyz", { x, v: [0, 0, 0] });
        m.addTetra([0, 1, 2, 3], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0, beta: 0.001 });
    });
    const m = w.mesh(mesh);
    const { x, v } = m.state();
    assert.equal(x.length, 12);
    const moved = m.incrementState(x, v.map(() => 0.25));
    assert.deepEqual(Array.from(m.stateIncrement(moved, x)), Array(12).fill(0.25));
    m.setState({ x: moved, v });
    assert.deepEqual(m.state().x, moved);
    assert.ok(Math.abs(m.massProperties().mass - 125 / 6) < 1e-12);
    assert.deepEqual(m.meshSurface(m.addMeshSurface({ nodes: [0, 1, 2] })), [{ kind: "tetrahedron", element: 0, face: 3 }]);
    assert.equal(m.meshSurfaces().length, 1);
    assert.deepEqual(m.contactSurfaces(), []);
    const slots = m.addAccumulators();
    m.accumulate(0, slots[0], [0, 0, 5]);
    assert.equal(m.appliedForces()[2], 5);
    w.step(1e-3);
    assert.equal(m.counts().matrixCalls, 1);
}

// The meshes of a system share the budgets of 65536 accumulators and 200000 surface faces: the largest amounts stay below
// 96 MiB, and one more is refused and changes nothing.
{
    const w = await world();
    const build = m => {
        for (const x of [[0, 0, 0], [0.5, 0, 0], [0, 0.5, 0], [0, 0, 0.5]]) m.addNode("xyz", { x, v: [0, 0, 0] });
        m.addTetra([0, 1, 2, 3], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0, beta: 0 });
    };
    const [a, b] = [0, 1].map(() => w.mesh(w.addMesh(build)));
    for (const m of [a, b]) {
        for (let i = 0; i < 8192; i++) m.addAccumulators();
        m.addMeshSurface({ faces: new Array(100000).fill({ kind: "tetrahedron", element: 0, face: 0 }) });
    }
    for (const m of [a, b]) {
        assert.throws(() => m.addAccumulator(0));
        assert.throws(() => m.addAccumulators());
        assert.throws(() => m.addMeshSurface({ nodes: [0, 1, 2] }));
        assert.equal(m.meshSurfaceCount(), 1);
        m.accumulate(3, 8191, [0, 0, 1]);
        assert.throws(() => m.accumulate(3, 8192, [0, 0, 1]));
    }
    // The mesh of a build call counts too.
    w.addMesh(m => {
        build(m);
        assert.throws(() => m.addAccumulator(0));
    });
    b.clearMeshSurfaces();
    assert.equal(b.addMeshSurface({ nodes: [0, 1, 2] }), 0);
    w.step(1e-3);
    console.log(`full accumulators and faces: memory ${w.memoryBytes()} bytes`);
    assert.ok(w.memoryBytes() < 96 * 2 ** 20, `memory ${w.memoryBytes()}`);
}
