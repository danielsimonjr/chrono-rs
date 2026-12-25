// Replays rust/tests/fea-shell-bst.csv (src/tests/rust/fea-shell-bst.sh)
// through the Wasm build: createShellBst sets up the two ChElementShellBST
// elements of the generator, moves their nodes and asks for every block.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShellBst } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-shell-bst.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const REFERENCE = [[0, 0, 0], [1, 0, 0.05], [0.3, 0.9, 0], [1.2, 0.8, 0.1], [-0.5, 0.6, -0.1], [0.5, -0.7, 0.05]];
const MOVED = [[0.01, -0.02, 0.03], [1.05, 0.02, 0.0], [0.28, 0.95, 0.04], [1.25, 0.75, 0.3], [-0.45, 0.62, -0.2],
    [0.52, -0.66, 0.15]];
// As the native replay: closed forms within 1e-12 of the largest entry of a
// block; the forward difference stiffness within 1.3 · 16 ulps of the largest
// internal force over the step 1e-10.
const CLOSED = 1e-12;
const stiffnessTolerance = forceScale => 1.3 * 16 * Number.EPSILON * forceScale / 1e-10;

const bst = await createShellBst(module);

function build(c) {
    const nodes = [];
    const index = [];
    for (let i = 0; i < 6; i++) {
        if (c === 1 && i === 4) { index.push(null); continue; }
        const n = bst.node(REFERENCE[i]);
        n.setOffsetVelLevel(3 * nodes.length);
        index.push(n);
        nodes.push(n);
    }
    const a = bst.material("isotropic", [70, 0.3], 1000);
    const b = bst.material("orthotropic", [50, 20, 0.25, 8], 1500);
    assert.deepEqual([a.getDensity(), b.getDensity()], [1000, 1500]);
    const el = bst.element();
    el.setNodes(index.slice(0, 3), index.slice(3));
    el.addLayer(0.04, 0, a);
    el.addLayer(0.06, 0.4, b);
    el.setupInitial();
    return { nodes, index, el };
}

function blocks(c) {
    const { nodes, index, el } = build(c);
    el.setCompiledQuirks(true);
    const out = [];
    const s = el.setup();
    out.push([s.area, ...s.l0, ...s.cM.flat(), ...s.cI.flat(), ...s.rI, ...s.phi0, ...s.Jux.flat(), s.thickness, ...s.layersZ,
        s.density]);
    const k = el.counts();
    out.push([k.numNodes, k.numCoordsPosLevel, k.nodeNumCoordsPosLevel, k.loadableNumCoordsPosLevel,
        k.loadableNumCoordsVelLevel, k.numFieldCoords, k.numSubBlocks, k.numLayers, k.isTriangleShell,
        k.isTriangleIntegrationNeeded, k.isTrianglePrismIntegrationNeeded]);
    index.forEach((n, i) => {
        if (!n) return;
        n.setPos(MOVED[i]);
        n.setPosDt([0.1 * i, -0.2 + 0.05 * i, 0.3 - 0.1 * i]);
    });
    const x = el.loadableGetStateBlockPosLevel();
    out.push([...el.getStateBlock(), ...x, ...el.loadableGetStateBlockVelLevel()]);
    const f = el.computeInternalForces();
    out.push([...f.forces, ...f.e, ...f.k, ...f.n, ...f.m, ...f.phi]);
    out.push(el.computeKRMmatricesGlobal(1.3, 0.7, 0.2).flat());
    out.push(el.computeKRMmatricesGlobal(0, 0, 0.5).flat());
    const lumped = el.eleIntLoadLumpedMassMd(Array(3 * nodes.length).fill(0.25), 0.125, 0.5);
    out.push([...lumped.md, lumped.error]);
    const frame = el.evaluateSectionFrame(0.2, 0.3);
    const displ = el.evaluateSectionDisplacement(0.2, 0.3);
    out.push([...el.evaluateSectionPoint(0.2, 0.3), ...displ.displ, ...displ.rotaz, ...frame.point, ...frame.rot,
        ...el.evaluateSectionVelNorm(0.2, 0.3, [1, 2, 3]), ...el.computeNormal(0.2, 0.3)]);
    const nf = el.computeNF(0.2, 0.3, [1.5, -2, 0.5]);
    const nfv = el.computeNFVolume(0.2, 0.3, 0.1, [1.5, -2, 0.5]);
    out.push([...nf.qi, nf.detJ, ...nfv.qi, nfv.detJ]);
    out.push(el.loadableStateIncrement(x, x.map((_, i) => 0.01 * (i + 1))));
    nodes.forEach((n, i) => n.setOffsetVelLevel(7 + 5 * i));
    nodes[1].setFixed(true);
    out.push(el.subBlocks().flatMap(b => [b.offset, b.size, b.active ? 1 : 0]));
    const sf = el.shapeFunctions(0.2, 0.3);
    out.push([...sf.N, ...sf.Nu, ...sf.Nv, ...sf.Nx, ...sf.Ny]);
    const v40 = x => Array(40).fill(x);
    out.push(el.eleIntLoadResidualF(v40(0.5), 0.7));
    assert.equal(el.generic().forcesUpToDate, true);
    out.push(el.eleIntLoadResidualMv(v40(0.5), v40(0).map((_, i) => 0.1 * (i + 1)), 0.3));
    const gm = el.genericLumpedMassMd(v40(0.25), 0.125, 0.5);
    const own = el.eleIntLoadLumpedMassMd(v40(0.25), 0.125, 0.5);
    out.push([...gm.md, gm.error, ...own.md, own.error]);
    const g = [0.5, -9.81, 1.2];
    out.push([...el.eleIntLoadResidualFGravity(v40(0.5), g, 0.6), ...el.computeGravityForces(g)]);
    out.push(el.computeMmatrixGlobal().flat());
    const k1 = el.loadKRMMatrices(0, 0, 0.4).flat();
    el.update();
    assert.equal(el.generic().forcesUpToDate, false);
    const k2 = el.loadKRMMatrices(1.1, 0.2, 0.3).flat();
    const gs = el.generic();
    out.push([...k1, ...k2, gs.supportsCheckpoint ? 1 : 0, gs.numCoordsPosLevelActive, gs.nodeNumCoordsPosLevelActive]);
    return { out, el, nodes };
}

let worst = 0, worstK = 0;
for (const c of [0, 1]) {
    const { out } = blocks(c);
    const forceScale = rows[18 * c + 3].slice(2).reduce((s, v) => Math.max(s, Math.abs(v)), 0);
    out.forEach((got, blk) => {
        const row = rows[18 * c + blk];
        assert.deepEqual(row.slice(0, 2), [c, blk]);
        const expected = row.slice(2);
        assert.equal(got.length, expected.length, `case ${c} block ${blk}`);
        const scale = expected.reduce((s, v) => Math.max(s, Math.abs(v)), 1);
        const stiffness = blk === 4 || blk === 17;
        const tol = stiffness ? stiffnessTolerance(forceScale) : CLOSED * scale;
        got.forEach((g, i) => {
            const err = Math.abs(g - expected[i]);
            if (stiffness) worstK = Math.max(worstK, err);
            else worst = Math.max(worst, err / scale);
            assert.ok(err <= tol, `case ${c} block ${blk} entry ${i}: ${g} vs ${expected[i]}`);
        });
    });
}
assert.equal(rows.length, 36);

// Queries, the velocity quirk and rejections.
const { el, nodes } = blocks(1);
const q = el.nodes();
assert.deepEqual(q.main, [nodes[0].handle, nodes[1].handle, nodes[2].handle]);
assert.equal(q.neighbours[1], null);
assert.deepEqual(q.used, q.variables);
assert.deepEqual(el.layers().map(l => l.density), [1000, 1500]);
assert.deepEqual(nodes[3].x0(), REFERENCE[3]);
assert.equal(nodes[1].isFixed(), true);
const withQuirk = el.evaluateSectionVelNorm(0.2, 0.3, [1, 2, 3]);
el.setCompiledQuirks(false);
const plain = el.evaluateSectionVelNorm(0.2, 0.3, [1, 2, 3]);
withQuirk.forEach((x, i) => assert.ok(Math.abs(x - plain[i] - [1, 2, 3][i]) < 1e-15));
const x = el.loadableGetStateBlockPosLevel();
const forces = el.computeInternalForcesImpl(x, x.map(() => 0));
assert.deepEqual(forces.forces, el.computeInternalForces().forces);
el.setLayerZreference(0.01);
assert.deepEqual(el.setup().layersZ, [0.01, 0.01 + 0.04, 0.01 + 0.04 + 0.06]);
el.setLayerZreferenceCentered();
el.update();
el.setAsNeutral();
assert.deepEqual(nodes[2].x0(), nodes[2].pos());
const before = el.setup();
assert.throws(() => el.computeInternalForcesImpl([1, 2], [3, 4]));
assert.throws(() => el.computeKRMmatricesGlobal(NaN));
assert.throws(() => el.addLayer(0, 0, bst.material("isotropic", [70, 0.3], 1000)));
assert.throws(() => el.setNodes([nodes[0], nodes[0], nodes[1]]));
assert.throws(() => el.evaluateSectionVelNorm(0.2, 0.3, [NaN, 0, 0]));
assert.throws(() => el.setLayerZreference(Infinity));
assert.throws(() => bst.material("isotropic", [70, 0.3], -1));
assert.throws(() => bst.material("isotropic", [70, 1.5], 1));
assert.throws(() => bst.node([NaN, 0, 0]));
assert.deepEqual(el.setup(), before);
assert.throws(() => el.variablesFbLoadInternalForces(1));
assert.throws(() => el.variablesFbIncrementMq());
assert.deepEqual(el.saveInternalState(), []);
el.loadInternalState([]);
assert.throws(() => el.loadInternalState([1]));
el.eleDoIntegration(0.5);
assert.deepEqual(el.injectKRMMatrices(), q.variables);
assert.throws(() => el.eleIntLoadResidualF(Array(10).fill(0), 1));
assert.deepEqual(el.computeGravityForces([0, 0, 0]), Array(15).fill(0));
// A degenerate triangle: the set-up is refused and the nodes keep their reference.
const line = bst.element();
const p = [bst.node([0, 0, 0]), bst.node([1, 0, 0]), bst.node([2, 0, 0])];
line.setNodes(p);
p[0].setPos([3, 0, 0]);
assert.throws(() => line.setupInitial());
assert.deepEqual(p[0].x0(), [0, 0, 0]);
assert.throws(() => line.computeInternalForces());
// The item limit: 4096 nodes per instance, the next is refused; memory stays small.
bst.clear();
for (let i = 0; i < 4096; i++) bst.node([i, 0, 0]);
assert.throws(() => bst.node([0, 0, 0]));
assert.ok(bst.memoryBytes() < 96 * 1024 * 1024);
bst.clear();
// A velocity offset at the top of u32 is refused, not wrapped: no trap, and the element still answers.
{
    const far = [bst.node([0, 0, 0]), bst.node([1, 0, 0]), bst.node([0, 1, 0])];
    const e = bst.element();
    e.setNodes(far);
    e.addLayer(0.01, 0, bst.material("isotropic", [70, 0.3], 1000));
    far[0].setOffsetVelLevel(4294967295);
    e.setupInitial();
    assert.throws(() => e.eleIntLoadLumpedMassMd([0, 0, 0, 0, 0, 0, 0, 0, 0], 0, 1));
    assert.throws(() => e.eleIntLoadResidualF(Array(9).fill(0), 1));
    assert.equal(e.setup().area, 0.5);
}
bst.clear();
// An element without layers or nodes answers with empty lists, not a refusal.
{
    const bare = bst.element();
    assert.deepEqual(bare.layers(), []);
    assert.deepEqual(bare.injectKRMMatrices(), []);
    assert.deepEqual(bare.subBlocks(), []);
}
bst.clear();
// The vector limit of one call: 3 * 4096 entries are accepted, one more is refused.
{
    const tri = [bst.node([0, 0, 0]), bst.node([1, 0, 0]), bst.node([0, 1, 0])];
    const e = bst.element();
    e.setNodes(tri);
    e.addLayer(0.01, 0, bst.material("isotropic", [70, 0.3], 1000));
    e.setupInitial();
    const big = Array(3 * 4096).fill(0);
    assert.equal(e.eleIntLoadResidualF(big, 1).length, big.length);
    assert.throws(() => e.eleIntLoadResidualF([...big, 0], 1));
    assert.equal(e.eleIntLoadResidualMv(big, big, 1).length, big.length);
    assert.throws(() => e.eleIntLoadResidualMv([...big, 0], [...big, 0], 1));
    assert.equal(e.genericLumpedMassMd(big, 0, 1).md.length, big.length);
    assert.throws(() => e.genericLumpedMassMd([...big, 0], 0, 1));
    assert.equal(e.eleIntLoadLumpedMassMd(big, 0, 1).md.length, big.length);
    assert.throws(() => e.eleIntLoadLumpedMassMd([...big, 0], 0, 1));
    assert.equal(e.eleIntLoadResidualFGravity(big, [0, 0, -9.81], 1).length, big.length);
    assert.throws(() => e.eleIntLoadResidualFGravity([...big, 0], [0, 0, -9.81], 1));
    assert.ok(bst.memoryBytes() < 96 * 1024 * 1024);
}
bst.clear();
// The layer limit: 256 layers per element, the next is refused with the layers unchanged.
const stack = bst.element();
const ply = bst.material("isotropic", [70, 0.3], 1000);
for (let i = 0; i < 256; i++) stack.addLayer(0.001, 0, ply);
assert.throws(() => stack.addLayer(0.001, 0, ply));
assert.equal(stack.layers().length, 256);
bst.clear();
console.log(`fea_shell_bst.mjs: ${rows.length} blocks, largest relative error ${worst.toExponential(2)}, stiffness ${worstK.toExponential(2)}`);
