// Replays rust/tests/fea-nodes.csv (src/tests/rust/fea-nodes.sh) through the
// Wasm build: the node objects of createFeaNodes run the script of setters,
// queries and state hooks of the six compiled C++ node classes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaNodes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-nodes.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Copies, sums and products of two or three inputs, as in the native replay.
const TOL = 1e-13;
const archives = await Promise.all([0, 1, 2, 3, 4, 5].map(i =>
    readFile(new URL(`fea-nodes-${i}.json`, import.meta.url), "utf8")));

const set = await createFeaNodes(module);
const nodes = [
    set.node("xyz", [[1, 2, 3]]),
    set.node("xyzD", [[-1, 0.5, 2], [0.6, 0.8, 0]]),
    set.node("xyzDD", [[0.25, -2, 1], [0, 1, 0], [0, 0, 1]]),
    set.node("xyzDDD", [[3, 1, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1]]),
    set.node("xyzP", [[0.5, -1, 2]]),
    set.node("curv", [[0.1, 0.2, 0.3], [-0.4, 0.5, 0.6], [0.7, -0.8, 0.9]]),
];
nodes.forEach(n => n.setCompiledQuirks(true));
const fill = (n, base, step) => Array.from({ length: n }, (_, i) => base + step * i);
const sentinel = n => fill(n, -9, 0);

function counts(n) {
    const c = n.counts();
    const head = [c.numCoordsPosLevel, c.numCoordsVelLevel, c.numCoordsPosLevelActive, c.numCoordsVelLevelActive];
    if (n.kind === "xyzP" || n.kind === "curv") return [...head, n.isFixed() ? 1 : 0];
    return [...head, c.loadableNumCoordsPosLevel, c.loadableNumCoordsVelLevel, c.numFieldCoords, c.numSubBlocks,
        c.subBlockOffset, c.subBlockSize, c.isSubBlockActive, c.density, c.fixed, c.isAllCoordsActive];
}

function run(n, op, a) {
    let o = [];
    switch (op) {
        case 0: break;
        case 1: { const r = n.nodeIntStateGather(a[0], sentinel(a[2]), a[1], sentinel(a[3])); o = [...r.x, ...r.v]; break; }
        case 2: n.nodeIntStateScatter(a[0], a.slice(4, 4 + a[2]), a[1], a.slice(4 + a[2], 4 + a[2] + a[3])); break;
        case 3: o = n.nodeIntStateGatherAcceleration(a[0], sentinel(a[1])); break;
        case 4: n.nodeIntStateScatterAcceleration(a[0], a.slice(2, 2 + a[1])); break;
        case 5: case 34: {
            const m = a[2], x = a.slice(3, 3 + m), dv = a.slice(3 + m, 3 + 2 * m);
            o = op === 5 ? n.nodeIntStateIncrement(a[0], sentinel(m), x, a[1], dv)
                : n.loadableStateIncrement(a[0], sentinel(m), x, a[1], dv);
            break;
        }
        case 6: { const m = a[2]; o = n.nodeIntStateGetIncrement(a[0], a.slice(3, 3 + m), a.slice(3 + m, 3 + 2 * m), a[1], sentinel(m)); break; }
        case 7: o = n.nodeIntLoadResidualF(a[0], fill(a[1], 0.5, 1), a[2]); break;
        case 8: o = n.nodeIntLoadResidualFApplied(a[0], fill(a[1], 0.5, 1), a[2]); break;
        case 9: o = n.nodeIntLoadResidualMv(a[0], fill(a[1], 0.5, 1), a.slice(3, 3 + a[1]), a[2]); break;
        case 10: { const r = n.nodeIntLoadLumpedMassMd(a[0], fill(a[1], 0, 0.25), 0.125, a[2]); o = [...r.md, r.error]; break; }
        case 11: n.nodeIntToDescriptor(a[0], a.slice(2, 2 + a[1]), a.slice(2 + a[1], 2 + 2 * a[1])); break;
        case 12: o = n.nodeIntFromDescriptor(a[0], sentinel(a[1])); break;
        case 13: n.variablesFbReset(); break;
        case 14: n.variablesFbLoadForces(a[0]); break;
        case 15: n.variablesQbLoadSpeed(); break;
        case 16: n.variablesQbSetSpeed(a[0]); break;
        case 17: n.variablesFbIncrementMq(); break;
        case 18: n.variablesQbIncrementPosition(a[0]); break;
        case 19: n.setFixed(a[0] !== 0); break;
        case 20: n.setBlockFixed(a[0], a[1] !== 0); break;
        case 21: if (n.kind === "xyzP") n.setFieldValue(a[1]); else n.setValue(a[0], a.slice(1, 4)); break;
        case 22: if (n.kind === "xyzP") n.setFieldRate(a[1]); else n.setRate(a[0], a.slice(1, 4)); break;
        case 23: if (n.kind !== "xyzP") n.setAcceleration(a[0], a.slice(1, 4)); break;
        case 24: n.setMass(a[0]); break;
        case 25: n.setBlockMass(a[0], a.slice(1, 4)); break;
        case 26: if (n.kind !== "curv") n.setX0(a.slice(0, 3)); break;
        case 27: if (n.kind === "xyzP") n.setLoad(a[0]); else if (n.kind !== "curv") n.setForce(a.slice(0, 3)); break;
        case 28: n.relax(); break;
        case 29: n.forceToRest(); break;
        case 30: n.setupInitial(); break;
        case 31: o = counts(n); break;
        case 32: o = n.loadableGetStateBlockPosLevel(a[0], sentinel(a[1])); break;
        case 33: o = n.loadableGetStateBlockVelLevel(a[0], sentinel(a[1])); break;
        case 35: { const r = n.computeNF(a.slice(0, 3), sentinel(a[3]), a.slice(4, 4 + a[3])); o = [...r.qi, r.detJ]; break; }
        case 36: o = [n.addAccumulator()]; break;
        case 37: n.accumulateForce(a[0], a.slice(1, 4)); break;
        case 38: n.emptyAccumulator(a[0]); break;
        case 39: o = n.accumulatedForce(a[0]); break;
        case 40: n.setIndex(a[0]); o = [n.index()]; break;
        case 41: { const v = n.loadableGetVariables(); o = [v.length, ...v]; break; }
        case 42: { const v = n.injectVariables(); o = [v.length, ...v]; break; }
        case 43: n.setOffsets(a[0], a[1]); break;
        case 45: {
            const cpp = archives[nodes.indexOf(n)];
            const own = n.archiveJSON();
            assert.equal(own, n.archiveJSON("node"));
            const saved = n.state();
            run(n, 21, [0, 9, 9, 9]);
            run(n, 22, [0, 9, 9, 9]);
            n.readArchive(cpp);
            assert.deepEqual(n.state(), saved);
            assert.equal(n.archiveJSON(), own);
            assert.ok(JSON.parse(own).node);
            break;
        }
        case 44: {
            o = [n.supportsCheckpoint() ? 1 : 0];
            assert.deepEqual(n.saveInternalState(), []);
            n.loadInternalState([]);
            assert.throws(() => n.loadInternalState([1]));
            break;
        }
        default: throw new Error(`operation ${op}`);
    }
    return o.length === 0 && op !== 36 ? n.state() : o;
}

let worst = 0;
rows.forEach((row, line) => {
    const [c, op, nargs] = row;
    const args = row.slice(3, 3 + nargs), expected = row.slice(3 + nargs);
    const got = run(nodes[c], op, args);
    assert.equal(got.length, expected.length, `row ${line} op ${op}`);
    got.forEach((g, i) => {
        worst = Math.max(worst, Math.abs(g - expected[i]));
        assert.ok(Math.abs(g - expected[i]) <= TOL, `row ${line} op ${op} entry ${i}: ${g} vs ${expected[i]}`);
    });
});
assert.ok(rows.length > 600);

// Queries without a row of their own, and rejected calls that leave the node unchanged.
const d = set.node("xyzDDD", [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]);
assert.deepEqual(d.value(2), [0, 1, 0]);
d.setRate(1, [1, 2, 3]);
assert.deepEqual(d.rate(1), [1, 2, 3]);
d.setAcceleration(3, [4, 5, 6]);
assert.deepEqual(d.acceleration(3), [4, 5, 6]);
d.setBlockMass(2, [1, 2, 3]);
assert.deepEqual(d.blockMass(2), [1, 2, 3]);
assert.equal(d.mass(), 0);
assert.equal(d.isBlockFixed(2), false);
assert.equal(d.updateActiveCoords(), 12);
d.setTotalMass(2.5);
assert.equal(d.totalMass(), 2.5);
assert.deepEqual(d.offsets(), [0, 0]);
assert.deepEqual(d.x0(), [0, 0, 0]);
assert.deepEqual(d.force(), [0, 0, 0]);
d.addAccumulator();
d.accumulateForce(0, [1, 0, 0]);
assert.deepEqual(d.appliedForce(), [1, 0, 0]);
assert.equal(d.numAccumulators(), 1);
assert.deepEqual(d.variables(2), { dof: 3, disabled: false, state: [0, 0, 0], force: [0, 0, 0], mass: [1, 2, 3] });
const p = set.node("xyzP", [[1, 2, 3]]);
p.setFieldValue(5);
p.setFieldRate(-1);
p.setLoad(7);
assert.deepEqual([p.fieldValue(), p.fieldRate(), p.load()], [5, -1, 7]);
const before = d.state();
assert.throws(() => d.nodeIntStateGather(0, sentinel(11), 0, sentinel(12)));
assert.throws(() => d.nodeIntStateScatter(1, sentinel(12), 0, sentinel(12)));
assert.throws(() => d.setValue(4, [1, 2, 3]));
assert.throws(() => d.setValue(0, [NaN, 2, 3]));
assert.throws(() => d.setBlockFixed(0, true));
// The field setters of ChNodeFEAxyzP are refused on a node with a position.
assert.throws(() => d.setFieldValue(5));
assert.throws(() => d.setFieldRate(5));
assert.throws(() => d.emptyAccumulator(1));
assert.throws(() => d.nodeIntStateGather(0, sentinel(4097), 0, sentinel(12)));
assert.throws(() => p.setAcceleration(0, [1, 1, 1]));
assert.throws(() => d.readArchive(archives[1]));
assert.throws(() => d.readArchive(archives[3], "other"));
assert.throws(() => d.readArchive(" ".repeat(65537)));
assert.throws(() => d.archiveJSON(""));
assert.deepEqual(d.state(), before);
for (let i = 1; i < 64; i++) d.addAccumulator();
assert.throws(() => d.addAccumulator());
assert.deepEqual(d.state(), before);
// The node limit of one instance, and memory well below 96 MiB.
for (let i = nodes.length + 2; i < 4096; i++) set.node("xyz", [[i, 0, 0]]);
assert.throws(() => set.node("xyz", [[0, 0, 0]]));
set.clear();
assert.equal(set.node("xyz", [[0, 0, 0]]).handle, 0);
const big = set.node("xyz", [[0, 0, 0]]);
assert.equal(big.nodeIntStateGather(0, sentinel(4096), 0, sentinel(4096)).x.length, 4096);
assert.ok(set.memoryBytes() < 96 << 20);
console.log(`fea nodes: ${rows.length} rows, largest error ${worst}`);
