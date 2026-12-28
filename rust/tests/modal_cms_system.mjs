import assert from "node:assert/strict";
// Write values to the DATA buffer of the module, as writeVectors of chrono.mjs does.
function writeData(w, values) {
    const at = w.mesh_values(values.length) >>> 0;
    new Float64Array(w.memory.buffer, at, values.length).set(values);
}
import { readFile } from "node:fs/promises";
import { createCmsItems } from "../web/chrono.mjs";

// Same file and declared tolerances as modal_cms_system.rs: exact counts, 1e-15 relative for the
// full matrices, 1e-8 relative for the reduction and the steps.
const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("modal-cms-system.csv", import.meta.url), "utf8")).trim().split("\n");
const linkLines = (await readFile(new URL("modal-cms-links.csv", import.meta.url), "utf8")).trim().split("\n");
const rows = (tag, table = lines) => table.filter(l => l.split(",")[0] === tag);

function reader(line) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    const mat = () => {
        const r = next(), c = next();
        at += r * c;
        return { rows: r, cols: c, data: v.slice(at - r * c, at) };
    };
    return { next, mat, vec: () => mat().data, skip: n => { at += n; }, done: () => assert.equal(at, v.length) };
}

let worst = 0, worstName = "";
function compare(what, a, b, tol) {
    assert.equal(a.length, b.length, what);
    const scale = b.reduce((s, x) => Math.max(s, Math.abs(x)), 0);
    let diff = 0;
    for (let i = 0; i < a.length; ++i) diff = Math.max(diff, Math.abs(a[i] - b[i]));
    const e = scale > 0 ? diff / scale : diff;
    if (e / tol > worst) [worst, worstName] = [e / tol, what];
    assert.ok(e <= tol, `${what}: relative error ${e} above ${tol}`);
}

// The scene of the generator, as modal_cms_system.rs builds it.
// With `moving`, the boundary body and node get the initial velocities of the generator.
const spin = [0.3, -0.5, 1.2], drift = [0.2, 0.1, -0.05];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
async function scene(moving = false, table = lines) {
    const items = await createCmsItems(module);
    const bodies = [], frames = [], boundaryNodes = [], internalNodes = [];
    for (const line of rows("2", table)) {
        const r = reader(line);
        r.next();
        const kind = r.next();
        if (kind === 0) {
            const boundary = r.next() === 1, fixed = r.next() === 1, mass = r.next();
            const inertia = r.vec(), position = r.vec(), rotation = r.vec();
            r.done();
            const item = { nodes: [{ position, rotation, mass, inertia, fixed }] };
            if (moving && bodies.length === 0) Object.assign(item.nodes[0], { velocity: drift, angularVelocity: spin });
            const id = boundary ? items.addBody(item) : items.addInternalBody(item);
            frames.push({ body: id });
            bodies.push(id);
        } else if (kind === 1) {
            const boundary = r.next() === 1, position = r.vec(), rotation = r.vec(), mass = r.next(), inertia = r.vec();
            r.done();
            const list = boundary ? boundaryNodes : internalNodes;
            frames.push({ mesh: boundary ? 0 : 1, node: list.length });
            const node = { position, rotation, mass, inertia };
            if (moving && boundary) {
                const c = cross(spin, position);
                Object.assign(node, { velocity: drift.map((x, i) => x + c[i]), angularVelocity: [0.31, -0.48, 1.19] });
            }
            list.push(node);
        }
    }
    const boundaryMesh = items.addMesh({ nodes: boundaryNodes });
    // Identifiers are consecutive: the internal mesh is the next item.
    const internalMesh = boundaryMesh + 1;
    const ref = k => frames[k].body !== undefined ? [frames[k].body, 0] : [[boundaryMesh, internalMesh][frames[k].mesh], frames[k].node];
    const blocks = [], links = [];
    for (const line of rows("2", table)) {
        const r = reader(line);
        r.next();
        const kind = r.next();
        if (kind === 2) {
            const a = r.next(), b = r.next(), stiffness = r.vec(), damping = r.vec(), mass = r.vec();
            r.done();
            blocks.push({ nodes: [ref(a), ref(b)], stiffness, damping, mass });
        } else if (kind === 3) {
            const boundary = r.next() === 1, active = r.next() === 1, a = r.next(), b = r.next(), cq = r.mat();
            r.done();
            const rowsOfLink = [];
            for (let i = 0; i < cq.rows; ++i)
                rowsOfLink.push({ nodes: [ref(a), ref(b)], jacobian: cq.data.slice(12 * i, 12 * i + 12) });
            links.push({ boundary, item: { rows: rowsOfLink, disabled: !active } });
        }
    }
    assert.equal(items.addInternalMesh({ nodes: internalNodes, blocks }), internalMesh);
    const linkIds = links.map(l => l.boundary ? items.addLink(l.item) : items.addInternalLink(l.item));
    const loads = items.addInternalOtherItem({});
    return { items, bodies, boundaryMesh, internalMesh, links: linkIds, loads, boundaryNodes, internalNodes, blocks, linkItems: links };
}

function countsRow(items) {
    const c = items.counts();
    const part = p => [p.bodies, p.links, p.meshes, p.otherItems, p.coordsPos, p.coordsVel, p.constraints,
        p.constraintsBilateral, p.constraintsUnilateral];
    assert.deepEqual([c.lists.bodies, c.lists.links, c.lists.meshes, c.lists.otherItems],
        [items.bodies().length, items.links().length, items.meshes().length, items.otherItems().length]);
    return [...part(c.internal), ...part(c.boundary), c.all.coordsPos, c.all.coordsVel, c.all.constraints,
        c.all.constraintsBilateral, c.all.constraintsUnilateral, 0, c.lists.bodies, c.lists.links, c.lists.meshes,
        c.lists.otherItems, items.bodiesInternal().length, items.linksInternal().length, items.meshesInternal().length,
        items.otherItemsInternal().length];
}

// The list operations of the generator.
{
    const s = await scene();
    const { items } = s;
    const expected = rows("1").map(l => l.split(",").slice(2).map(Number));
    assert.equal(expected.length, 12);
    const check = op => assert.deepEqual(countsRow(items), expected[op], `operation ${op}`);
    const [b3, fix3, off] = [s.bodies[2], s.links[2], s.links[3]];
    check(0);
    items.removeInternalBody(b3);
    check(1);
    items.removeInternalLink(fix3);
    check(2);
    // The removed items come back with new identifiers, as new shared pointers would.
    const body = rows("2").map(reader).find(r => { r.next(); return r.next() === 0 && r.next() === 0 && r.next() === 0; });
    const mass = body.next(), inertia = body.vec(), position = body.vec(), rotation = body.vec();
    const b3New = items.addInternal("body", { nodes: [{ position, rotation, mass, inertia }] });
    const fix3Item = s.linkItems[2].item;
    const remap = r => r[0] === b3 ? [b3New, 0] : r;
    items.addInternal("link", { rows: fix3Item.rows.map(r => ({ ...r, nodes: r.nodes.map(remap) })) });
    check(3);
    items.removeInternal(s.loads);
    check(4);
    items.addInternal("other", {});
    items.removeInternalMesh(s.internalMesh);
    check(5);
    // The mesh comes back with a new identifier; its elements name its own nodes by that identifier.
    items.addInternal("mesh", { nodes: s.internalNodes });
    items.removeInternal(off);
    check(6);
    items.removeAllInternalBodies();
    check(7);
    items.removeAllInternalLinks();
    check(8);
    items.removeAllInternalMeshes();
    check(9);
    items.removeAllInternalOtherItems();
    check(10);
    items.clear();
    check(11);
}

// Rejections leave the lists unchanged; the largest accepted node count and one more.
{
    const s = await scene();
    const { items } = s;
    const before = countsRow(items);
    const unit = { position: [0, 0, 0], rotation: [1, 0, 0, 0], mass: 1, inertia: [1, 0, 0, 0, 1, 0, 0, 0, 1] };
    assert.throws(() => items.removeInternalLink(s.bodies[2]));
    assert.throws(() => items.removeInternalBody(s.bodies[0]));
    assert.throws(() => items.removeInternal(9999));
    assert.throws(() => items.addInternalBody({ nodes: [{ ...unit, rotation: [2, 0, 0, 0] }] }));
    assert.throws(() => items.addInternalBody({ nodes: [{ ...unit, mass: -1 }] }));
    assert.throws(() => items.addBody({ rows: [] }));
    assert.throws(() => items.setDisabled(s.bodies[0], true));
    // The load container leaves its own list only.
    assert.throws(() => items.removeInternalBody(s.loads));
    items.removeInternalOtherItem(s.loads);
    assert.equal(items.counts().internal.otherItems, 0);
    assert.throws(() => items.removeInternalOtherItem(s.loads));
    items.addInternalOtherItem({});
    assert.equal(items.counts().internal.otherItems, 1);
    const used = 9;
    assert.throws(() => items.addInternalMesh({ nodes: Array(120 - used + 1).fill(unit) }));
    assert.deepEqual(countsRow(items), before);
    items.addInternalMesh({ nodes: Array(120 - used).fill(unit) });
    assert.equal(items.counts().internal.meshes, before[2] + 1);
    // The largest block over all 120 nodes (3 x 720² entries, below the cap of 2^21) assembles below 96 MiB; a
    // second one exceeds the cap and is refused.
    const mesh = items.meshesInternal().at(-1);
    const refs = [[s.bodies[0], 0], [s.bodies[1], 0], [s.bodies[2], 0], [s.bodies[3], 0], [s.boundaryMesh, 0],
        ...[0, 1, 2, 3].map(k => [s.internalMesh, k]), ...Array.from({ length: 111 }, (_, k) => [mesh, k])];
    const size = 720 * 720;
    const diagonal = new Float64Array(size);
    for (let i = 0; i < 720; ++i) diagonal[i * 721] = 1;
    const big = { blocks: [{ nodes: refs, stiffness: diagonal, damping: new Float64Array(size), mass: diagonal }] };
    items.addInternalOtherItem(big);
    const counted = countsRow(items);
    assert.throws(() => items.addInternalOtherItem(big));
    assert.deepEqual(countsRow(items), counted);
    const full = items.subassemblyMatrices();
    assert.equal(full.mass.rows, 6 * (120 - 2));
    // The largest container archived and restored; reduced with 100 modes, stepped, its reduced model saved,
    // loaded and stepped again: all below 96 MiB. Archives above the caps are refused.
    const archived = items.archiveOut();
    items.archiveIn(archived);
    assert.deepEqual(items.subassemblyMatrices().mass.data, full.mass.data);
    const interior = full.mass.rows - 12;
    const modes = { eigenvalues: Array.from({ length: 100 }, (_, j) => -1 - j), vectors: Array.from({ length: 100 },
        (_, j) => Float64Array.from({ length: interior }, (_, i) => Math.sin((i + 1) * (j + 1)))) };
    items.reduce({ modes, framePosition: [0, 0, 0], frameRotation: [1, 0, 0, 0], gravity: [0, -9.81, 0], alpha: 0, beta: 0 });
    const stepped = items.step(1e-3, 2);
    const model = items.saveReducedModel();
    const next = items.step(1e-3);
    assert.deepEqual(Array.from(items.loadReducedModel(model).x), Array.from(stepped.x));
    assert.deepEqual(Array.from(items.step(1e-3).x), Array.from(next.x));
    const bytes = instances.at(-1).memory.buffer.byteLength;
    assert.ok(bytes < 96 * 1024 * 1024, `${bytes} bytes`);
    console.log(`largest container, archived, reduced with 100 modes and its model reloaded: ${(bytes / 2 ** 20).toFixed(1)} MiB, archives of ${(archived.length / 2 ** 20).toFixed(1)} and ${(model.length / 2 ** 20).toFixed(1)} MiB`);
    const over = (size, bytes) => { const b = new Uint8Array(size + 1); b.set(bytes.subarray(0, 12)); return b; };
    assert.throws(() => items.archiveIn(over(24 << 20, archived)));
    assert.throws(() => items.loadReducedModel(over(32 << 20, model)));
    // A fixed mesh node has no coordinates (ChMesh::Setup).
    {
        const u = await scene();
        const before = u.items.counts();
        u.items.addInternalMesh({ nodes: [unit, { ...unit, fixed: true }] });
        const after = u.items.counts();
        assert.equal(after.internal.coordsVel, before.internal.coordsVel + 6);
        assert.equal(after.internal.coordsPos, before.internal.coordsPos + 7);
        assert.equal(u.items.subassemblyMatrices().mass.rows, after.all.coordsVel);
    }
    // A row on a node that is not in the assembly: no matrices.
    const t = await scene();
    t.items.removeInternalBody(t.bodies[2]);
    assert.throws(() => t.items.subassemblyMatrices());
}

// The full matrices, the files of WriteSubassemblyMatrices, the reduction and the steps.
const s = await scene();
{
    const r = reader(rows("3")[0]);
    r.next();
    const [m, k, d, cq] = [r.mat(), r.mat(), r.mat(), r.mat()];
    r.done();
    const got = s.items.subassemblyMatrices();
    for (const [name, a, b] of [["M", got.mass, m], ["K", got.stiffness, k], ["R", got.damping, d], ["Cq", got.jacobian, cq]]) {
        assert.deepEqual([a.rows, a.cols], [b.rows, b.cols], name);
        compare(name, a.data, b.data, 1e-15);
    }
    const files = s.items.writeSubassemblyMatrices({ stiffness: false, damping: false });
    assert.deepEqual(Object.keys(files), ["_M.dat", "_Cq.dat"]);
    assert.equal(files["_M.dat"].trim().split("\n").length, m.data.filter(x => x !== 0).length);
    assert.match(files["_M.dat"].split("\n")[0], /^1 1 \d\.\d{12}e[+-]\d\d$/);
}
{
    const r = reader(rows("4")[0]);
    r.next();
    r.next();
    const alpha = r.next(), beta = r.next(), gravity = r.vec(), framePosition = r.vec(), frameRotation = r.vec();
    r.vec();
    const eigenvalues = r.vec(), vectors = r.mat(), frequencies = r.vec();
    const [psi, mRed, kRed, rRed] = [r.mat(), r.mat(), r.mat(), r.mat()];
    r.done();
    const modeVectors = [];
    for (let j = 0; j < vectors.cols; ++j)
        modeVectors.push(Array.from({ length: vectors.rows }, (_, i) => vectors.data[i * vectors.cols + j]));
    const m = await scene(true);
    const options = { modes: { eigenvalues, vectors: modeVectors }, framePosition, frameRotation, gravity, alpha, beta,
        internalNodesUpdate: true };
    // A rejected reduction keeps no system: stepping still throws.
    assert.throws(() => m.items.reduce({ ...options, frameRotation: [2, 0, 0, 0] }));
    assert.throws(() => m.items.step(2e-3));
    // ArchiveOut and ArchiveIn: the restored lists give the same counts and matrices; a damaged archive is
    // rejected with the lists unchanged.
    {
        const archive = m.items.archiveOut();
        const counts = m.items.counts(), matrices = m.items.subassemblyMatrices();
        m.items.clear();
        assert.notDeepEqual(m.items.counts(), counts);
        m.items.archiveIn(archive);
        assert.deepEqual(m.items.counts(), counts);
        assert.deepEqual(m.items.subassemblyMatrices(), matrices);
        const damaged = archive.slice();
        damaged[damaged.length >> 1] ^= 0x04;
        assert.throws(() => m.items.archiveIn(damaged));
        assert.deepEqual(m.items.subassemblyMatrices(), matrices);
    }
    // ComputeMassCenterFrame: Chrono's F0 position, and its axes up to order and signs with compiledQuirks.
    {
        const f = m.items.massCenterFrame({ compiledQuirks: true });
        compare("centre of mass", f.position, options.framePosition, 1e-12);
        const rot = ([w, x, y, z]) => [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
        const [a, b] = [rot(f.rotation), rot(options.frameRotation)];
        for (let i = 0; i < 3; ++i) for (let k = 0; k < 3; ++k) {
            const d = Math.abs(a[0][i] * b[0][k] + a[1][i] * b[1][k] + a[2][i] * b[2][k]);
            assert.ok(Math.min(d, Math.abs(d - 1)) < 1e-8, `axis ${i} ${k}: ${d}`);
        }
        assert.ok(m.items.massCenterFrame().mass === f.mass);
    }
    const red = m.items.reduce(options);
    compare("frequencies", red.frequencies, frequencies, 1e-12);
    for (const [name, a, b] of [["Psi", red.psi, psi], ["M_red", red.mass, mRed], ["K_red", red.stiffness, kRed], ["R_red", red.damping, rRed]])
        compare(name, a.data, b.data, 1e-8);
    const applied = new Array(30).fill(0);
    applied.splice(0, 3, 0.8, -0.3, 0.5);
    assert.throws(() => m.items.setApplied(new Array(29).fill(0)));
    m.items.setApplied(applied);
    assert.equal(red.modalSolver, "qr");
    assert.equal(m.items.supportsCheckpoint(), rows("10")[0].split(",")[2] === "1");
    const reactions = rows("8").map(l => l.split(",").slice(2).map(Number));
    let state = red.state;
    let x39 = null;
    for (const line of rows("5")) {
        const q = reader(line);
        q.next();
        const step = q.next(), time = q.next(), x = q.vec(), v = q.vec(), acc = q.vec(), fp = q.vec(), fq = q.vec();
        q.done();
        if (step > 0) {
            // Rejected steps change nothing.
            assert.throws(() => m.items.step(-1));
            assert.throws(() => m.items.step(2e-3, 10001));
            state = m.items.step(2e-3);
        }
        assert.ok(Math.abs(state.time - time) < 1e-15);
        compare(`step ${step} x`, state.x, x, 1e-8);
        compare(`step ${step} v`, state.v, v, 1e-8);
        compare(`step ${step} frame`, [...state.framePosition, ...state.frameRotation], [...fp, ...fq], 1e-8);
        if (step > 0) compare(`step ${step} acceleration`, state.accelerations, acc, 1e-8);
        // IntStateScatterReactions: the internal multipliers after each step (modal_cms_system.rs).
        if (step > 0) compare(`step ${step} reactions`, m.items.internalReactions(), reactions[step - 1], 1e-8);
        if (step === 39) x39 = Array.from(state.x);
        if (step === 40) {
            // IntStateGetIncrement from the table states (closed form, 1e-14), then the Jacobian of the
            // quadratic velocity terms at the corotated velocities of the table (1e-8, the state of the steps).
            const q9 = reader(rows("9")[0]);
            q9.next();
            const xn = q9.vec(), xo = q9.vec(), dv = q9.vec();
            q9.done();
            compare("increment", m.items.stateIncrement(xn, xo), dv, 1e-14);
            assert.throws(() => m.items.stateIncrement(xn.slice(1), xo.slice(1)));
            assert.throws(() => m.items.stateIncrement(xn, xo.map(() => NaN)));
            assert.ok(m.items.stateIncrement(Array.from(state.x), x39).length === dv.length);
            const q11 = reader(rows("11")[0]);
            q11.next();
            const vLoc = q11.vec(), jac = q11.mat();
            q11.done();
            const j = m.items.quadraticVelocityJacobian(vLoc);
            assert.deepEqual([j.rows, j.cols], [jac.rows, jac.cols]);
            compare("quadratic velocity Jacobian", j.data, jac.data, 1e-8);
            assert.throws(() => m.items.quadraticVelocityJacobian(vLoc.slice(1)));
            assert.throws(() => m.items.quadraticVelocityJacobian(vLoc.map(() => NaN)));
        }
    }
    assert.equal(m.items.supportsCheckpoint(), rows("10")[0].split(",")[2] === "1");
    // SaveReducedModel after the steps, IntLoadLumpedMass_Md (the historical estimate with compiledQuirks, the
    // upper off-diagonal sum of the modal mass otherwise), ForceToRest, then LoadReducedModel brings the state back.
    const archive = m.items.saveReducedModel();
    for (const line of rows("6")) {
        const q = reader(line);
        q.next();
        const fill = q.next(), md = q.vec(), err = q.next();
        q.done();
        const quirk = m.items.lumpedMass({ c: 0.7, fill, err: 0.5, compiledQuirks: true });
        compare(`lumped mass ${fill}`, quirk.md, md, 1e-8);
        const archived = quirk.md.slice(1).reduce((sum, value) => sum + value, 0.5);
        compare(`archived lumping error ${fill}`, [quirk.err], [archived], 1e-12);
        assert.ok(Math.abs(quirk.err - err) > 1);
        const own = m.items.lumpedMass({ c: 0.7, fill, err: 0.5 });
        assert.deepEqual(own.md, quirk.md);
        compare(`lumped mass error ${fill}`, [own.err], [err], 1e-8);
    }
    assert.throws(() => m.items.lumpedMass({ c: NaN }));
    {
        const q = reader(rows("7")[0]);
        q.next();
        const x = q.vec(), v = q.vec(), acc = q.vec();
        q.done();
        const rest = m.items.forceToRest();
        compare("rest x", rest.x, x, 1e-8);
        assert.ok([...rest.v, ...rest.accelerations, ...v, ...acc].every(z => z === 0));
    }
    const loaded = m.items.loadReducedModel(archive);
    assert.deepEqual(Array.from(loaded.x), Array.from(state.x));
    assert.deepEqual(Array.from(loaded.v), Array.from(state.v));
    const damaged = archive.slice();
    damaged[damaged.length >> 1] ^= 0x10;
    assert.throws(() => m.items.loadReducedModel(damaged));
    const first = m.items.step(2e-3);
    m.items.loadReducedModel(archive);
    assert.deepEqual(Array.from(m.items.step(2e-3).x), Array.from(first.x));
    const bytes = instances.at(-1).memory.buffer.byteLength;
    assert.ok(bytes < 96 * 1024 * 1024, `${bytes} bytes`);
    // Hostile arguments to every cms export with a live system: no trap, and the system still steps.
    {
        const w = instances.at(-1);
        const vals = [0, 1, -1, 2 ** 31, 2 ** 32 - 1, NaN, Infinity, -Infinity, 1e300, 0.5];
        const live = ["cms_system_increment", "cms_system_jacobian", "cms_system_reactions", "cms_system_lumped_mass",
            "cms_system_step", "cms_system_set_applied", "cms_supports_checkpoint", "cms_items_mass_center"];
        for (const name of live) {
            for (let k = 0; k < 40; k++) {
                const args = Array.from({ length: w[name].length }, (_, i) => vals[(k * 7 + i * 3) % vals.length]);
                for (const data of [[], [NaN], new Array(53).fill(1e308), new Array(54).fill(0)]) {
                    writeData(w, data);
                    try { w[name](...args); } catch (e) { assert.fail(`${name}(${args}) trapped: ${e.message}`); }
                }
            }
        }
        m.items.loadReducedModel(archive);
        assert.ok(m.items.step(2e-3).x.every(Number.isFinite));
    }
    // SetModalSolver(ChSolverSparseLU) with the same modes (row 12, 1e-8).
    {
        const q = reader(rows("12")[0]);
        q.next();
        assert.equal(q.next(), 1);
        const [psiLu, mLu, kLu, rLu] = [q.mat(), q.mat(), q.mat(), q.mat()];
        q.done();
        const lu = (await scene(true)).items;
        assert.throws(() => lu.reduce({ ...options, modalSolver: "cholesky" }));
        const r = lu.reduce({ ...options, modalSolver: "lu" });
        assert.equal(r.modalSolver, "lu");
        for (const [name, a, b] of [["Psi LU", r.psi, psiLu], ["M_red LU", r.mass, mLu], ["K_red LU", r.stiffness, kLu],
            ["R_red LU", r.damping, rLu]])
            compare(name, a.data, b.data, 1e-8);
    }
}

// The rows of an imposed motion and of a mate between boundary items, with the tolerances of modal_cms_system.rs: states
// 9e-10 relative, multipliers 3e-11 relative to the largest, violations 1.5e-15.
{
    const s = await scene(true, linkLines);
    const r = reader(rows("4", linkLines)[0]);
    r.skip(2);
    const alpha = r.next(), beta = r.next(), gravity = r.vec(), framePosition = r.vec(), frameRotation = r.vec();
    r.vec();
    const eigenvalues = r.vec(), vectors = r.mat();
    const modes = { eigenvalues, vectors: eigenvalues.map((_, j) =>
        Array.from({ length: vectors.rows }, (_, i) => vectors.data[i * vectors.cols + j])) };
    const boundaryLinks = rows("13", linkLines).map(line => {
        const q = reader(line);
        q.next();
        const link = s.links[q.next()];
        const constrain = ["x", "y", "z", "rx", "ry", "rz"].filter(() => q.next() === 1);
        const [frame1, frame2] = [0, 1].map(() => ({ position: q.vec(), rotation: q.vec() }));
        if (q.next() === 0) return { link, frame1, frame2, constrain };
        const laws = Array.from({ length: 6 }, () => {
            const [kind, a, b, c, d] = Array.from({ length: 5 }, q.next);
            return [{ kind: "constant", value: a }, { kind: "ramp", intercept: a, slope: b },
                { kind: "sine", amplitude: a, frequencyHz: b, phase: c, shift: d }][kind];
        });
        return { link, frame1, frame2, motion: { position: laws.slice(0, 3), angles: laws.slice(3) } };
    });
    const options = { modes, framePosition, frameRotation, gravity, alpha, beta, internalNodesUpdate: true };
    const [drive, rest] = boundaryLinks;
    for (const wrong of [[], [drive], [drive, drive], [drive, { ...rest, link: 9999 }], [drive, { ...rest, constrain: ["z"] }],
        [drive, { ...rest, extra: 1 }], [drive, { ...rest, frame1: { position: [0, 0, 0], rotation: [2, 0, 0, 0] } }]])
        assert.throws(() => s.items.reduce({ ...options, boundaryLinks: wrong }));
    let state = s.items.reduce({ ...options, boundaryLinks }).state;
    const applied = new Array(30).fill(0);
    applied.splice(0, 3, 0.8, -0.3, 0.5);
    s.items.setApplied(applied);
    const expected = rows("14", linkLines);
    assert.equal(expected.length, 40);
    for (const line of rows("5", linkLines)) {
        const q = reader(line);
        q.next();
        const step = q.next(), time = q.next(), x = q.vec(), v = q.vec(), acc = q.vec(), fp = q.vec(), fq = q.vec();
        if (step > 0) state = s.items.step(2e-3);
        assert.ok(Math.abs(state.time - time) < 1e-15);
        compare(`links, step ${step} x`, state.x, x, 9e-10);
        compare(`links, step ${step} v`, state.v, v, 9e-10);
        compare(`links, step ${step} frame`, [...state.framePosition, ...state.frameRotation], [...fp, ...fq], 9e-10);
        const links = s.items.boundaryReactions();
        assert.deepEqual(links.map(l => l.multipliers.length), [6, 2]);
        if (step === 0) continue;
        compare(`links, step ${step} acceleration`, state.accelerations, acc, 9e-10);
        const e = reader(expected[step - 1]);
        e.skip(2);
        compare(`links, step ${step} multipliers`, links.flatMap(l => l.multipliers), e.vec(), 3e-11);
        const violations = [...e.vec(), ...e.vec()];
        e.done();
        links.flatMap(l => l.violations).forEach((c, i) => assert.ok(Math.abs(c - violations[i]) <= 1.5e-15, `step ${step} row ${i}`));
    }
}

console.log(`modal-cms-system: worst fraction of the tolerance ${worst.toExponential(3)} (${worstName})`);
