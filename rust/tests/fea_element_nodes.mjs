// Replays rust/tests/fea-element-nodes.csv (src/tests/rust/fea-element-nodes.sh) through the Wasm build: the node
// bookkeeping and the ChLoadable interface of the 19 element classes with createFeaNodes().element.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaNodes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-element-nodes.csv", import.meta.url), "utf8");
// The bounds of the native replay: a frame node normalizes its quaternion again and keeps
// its angular velocity as a quaternion rate; the rest is equal.
const STATE = 1e-15;
const INCREMENT = 2e-15;

// Class, kind of the nodes and their number of vectors.
const CLASSES = [["CableANCF", "xyzD"], ["BeamANCF_3243", "xyzDDD"], ["BeamANCF_3333", "xyzDD"],
    ["ShellANCF_3423", "xyzD"], ["ShellANCF_3443", "xyzDDD"], ["ShellANCF_3833", "xyzDD"], ["HexaANCF_3813", "xyz"],
    ["HexaANCF_3813_9", "xyz"], ["HexaANCF_3843", "xyzDDD"], ["BeamEuler", "frame"], ["BeamTaperedTimoshenko", "frame"],
    ["BeamIGA", "frame"], ["ShellReissner4", "frame"], ["ShellBST", "xyz"], ["TetraCorot_4", "xyz"],
    ["TetraCorot_4_P", "xyzP"], ["TetraCorot_10", "xyz"], ["HexaCorot_8", "xyz"], ["HexaCorot_20", "xyz"]];
const SIZES = { xyz: [3, 3], xyzD: [6, 6], xyzDD: [9, 9], xyzDDD: [12, 12], xyzP: [4, 1], curv: [9, 9], frame: [7, 6] };

const cases = new Map();
for (const line of csv.trim().split("\n")) {
    const [c, variant, code, ...values] = line.split(",").map(Number);
    const key = `${c},${variant}`;
    if (!cases.has(key)) cases.set(key, { c, variant, rows: [] });
    cases.get(key).rows[code] = values;
}
assert.equal(cases.size, 45);

const fea = await createFeaNodes(module);
const triples = v => Array.from({ length: v.length / 3 }, (_, i) => v.slice(3 * i, 3 * i + 3));

function build({ c, variant, rows }) {
    const kinds = Array.from({ length: rows[1][0] }, (_, n) =>
        CLASSES[c][0] === "HexaANCF_3813_9" && n === 8 ? "curv" : CLASSES[c][1]);
    let at = 0;
    let rate = kinds.reduce((sum, k) => sum + SIZES[k][0], 0);
    return kinds.map((kind, n) => {
        const p = rows[0].slice(at, at += SIZES[kind][0]);
        const r = rows[0].slice(rate, rate += SIZES[kind][1]);
        const node = kind === "frame" ? fea.frameNode(p.slice(0, 3), p.slice(3))
            : fea.node(kind, triples(p.slice(0, kind === "xyzP" ? 3 : p.length)));
        if (kind === "frame") {
            node.setPosDt(r.slice(0, 3));
            node.setAngVelLocal(r.slice(3));
        } else if (kind === "xyzP") {
            node.setFieldValue(p[3]);
            node.setFieldRate(r[0]);
        } else {
            triples(r).forEach((v, k) => node.setRate(k, v));
            if (variant === 2 && n === 0) node.setBlockFixed(r.length / 3 - 1, true);
        }
        node.setOffsets(11 + 7 * n, 3 + 5 * n);
        if (variant === 1 && n === 1) node.setFixed(true);
        return node;
    });
}
const counts = el => [el.numNodes(), el.numCoordsPosLevel(), el.numCoordsPosLevelActive(),
    el.loadableNumCoordsPosLevel(), el.loadableNumCoordsVelLevel(), el.numFieldCoords(), el.numSubBlocks()];
const step = n => Array.from({ length: n }, (_, i) => (i % 2 ? -0.01 : 0.01) * (i + 1));

let state = 0;
let increment = 0;
const worst = (a, b) => a.reduce((m, x, i) => Math.max(m, Math.abs(x - b[i])), a.length === b.length ? 0 : Infinity);
for (const item of cases.values()) {
    const { c, rows } = item;
    const [kind, node] = CLASSES[c];
    const nodes = build(item);
    const el = fea.element(kind, nodes, { compiledQuirks: true });
    assert.equal(el.kind, kind);
    assert.deepEqual(counts(el), rows[1], kind);
    const perNode = nodes.flatMap((n, i) => {
        assert.equal(el.node(i), n);
        const active = kind === "HexaANCF_3813_9" && i === 8 ? -1 : Number(el.isSubBlockActive(i));
        return [el.nodeNumCoordsPosLevel(i), el.nodeNumCoordsPosLevelActive(i), el.subBlockOffset(i), el.subBlockSize(i),
            active, i];
    });
    assert.deepEqual(perNode, rows[2], kind);
    const n = rows[3].length;
    const x = el.loadableGetStateBlockPosLevel(2, Array(n).fill(-1));
    const w = el.loadableGetStateBlockVelLevel(3, Array(n).fill(-1));
    if (node === "frame") state = Math.max(state, worst(x, rows[3]), worst(w, rows[4]));
    else assert.deepEqual([x, w], [rows[3], rows[4]], kind);
    increment = Math.max(increment, worst(el.loadableStateIncrement(2, Array(n).fill(0.5), x, 3, step(n)), rows[5]));
    assert.deepEqual(el.loadableGetVariables().flat(), rows[6], kind);

    // The documented results, which are the default.
    const documented = fea.element(kind, nodes);
    if (kind === "HexaANCF_3813") {
        const got = documented.loadableStateIncrement(2, Array(n).fill(0.5), x, 3, step(n));
        assert.deepEqual(got.slice(2, 26), x.slice(2, 26).map((v, i) => v + step(n)[3 + i]));
    }
    if (kind === "TetraCorot_4_P") {
        assert.deepEqual([documented.loadableNumCoordsPosLevel(), documented.loadableNumCoordsVelLevel()], [4, 4]);
    }
    if (kind.includes("ANCF")) {
        const sum = rows[2].filter((_, i) => i % 6 === 1).reduce((a, b) => a + b, 0);
        assert.equal(documented.numCoordsPosLevelActive(), sum, kind);
    }
}
assert.ok(state <= STATE, `state ${state}`);
assert.ok(increment <= INCREMENT, `increment ${increment}`);

// Rejected input changes nothing.
fea.clear();
const points = Array.from({ length: 11 }, (_, i) => fea.node("xyz", [[i, 0, 0]]));
const frame = fea.frameNode([0, 0, 0], [1, 0, 0, 0]);
for (const [kind, nodes] of [["TetraCorot_10", points.slice(0, 9)], ["TetraCorot_10", points], ["CableANCF", points.slice(0, 2)],
    ["BeamEuler", points.slice(0, 2)], ["ShellBST", [frame, frame, frame]], ["TetraCorot4", points.slice(0, 4)],
    ["BeamIGA", Array(65).fill(frame)], ["BeamIGA", [frame]], ["ShellBST", [points[0], points[1], { handle: 2 }]]]) {
    assert.throws(() => fea.element(kind, nodes), kind);
}
assert.equal(fea.element("BeamIGA", Array(64).fill(frame)).numCoordsPosLevel(), 384);
const el = fea.element("TetraCorot_10", points.slice(0, 10));
const zero = Array(30).fill(0);
assert.throws(() => el.node(10));
assert.throws(() => el.subBlockSize(10));
assert.throws(() => el.loadableGetStateBlockPosLevel(1, zero));
assert.throws(() => el.loadableGetStateBlockVelLevel(0, Array(4097).fill(0)));
assert.throws(() => el.loadableStateIncrement(0, zero, zero, 1, zero));
assert.throws(() => el.loadableStateIncrement(0, zero, zero.with(29, Number.MAX_VALUE), 0, zero.with(29, Number.MAX_VALUE)));
assert.throws(() => el.loadableStateIncrement(0, zero, zero.with(3, NaN), 0, zero));
assert.throws(() => fea.element("TetraCorot_10", points.slice(0, 10), { compiledQuirks: 1 }));
assert.deepEqual(el.loadableGetStateBlockPosLevel(0, zero), points.slice(0, 10).flatMap((_, i) => [i, 0, 0]));
fea.clear();
assert.throws(() => el.numNodes());
console.log(`fea element nodes: ${cases.size} elements of ${CLASSES.length} classes, state error ${state}, ` +
    `increment error ${increment}`);
