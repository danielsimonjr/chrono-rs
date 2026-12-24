// Replays rust/tests/fea-node-rot.csv (src/tests/rust/fea-node-rot.sh) through
// the Wasm build: frameNode of createFeaNodes runs the script of setters,
// queries, state and solver hooks, accumulators, checkpoint state and archive
// of the compiled ChNodeFEAxyzrot.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaNodes } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-node-rot.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const archive = await readFile(new URL("fea-node-rot.json", import.meta.url), "utf8");
// Quaternion products, rotation vectors and sines differ from the compiled
// class by a few ulps, as in the native replay.
const TOL = 1e-12;

const set = await createFeaNodes(module);
const axis = [1, 2, -1].map(x => x / Math.sqrt(6));
const s = Math.sin(0.35);
const n = set.frameNode([1, -2, 0.5], [Math.cos(0.35), ...axis.map(x => x * s)]);
const fill = (k, base, step) => Array.from({ length: k }, (_, i) => base + step * i);
const sentinel = k => fill(k, -9, 0);

function run(op, a) {
    let o = [];
    const nx = a[2], nv = a[3];
    switch (op) {
        case 0: break;
        case 1: { const g = n.nodeIntStateGather(a[0], sentinel(a[2]), a[1], sentinel(a[3])); o = [...g.x, ...g.v]; break; }
        case 2: n.nodeIntStateScatter(a[0], a.slice(4, 4 + nx), a[1], a.slice(4 + nx, 4 + nx + nv)); break;
        case 3: o = n.nodeIntStateGatherAcceleration(a[0], sentinel(a[1])); break;
        case 4: n.nodeIntStateScatterAcceleration(a[0], a.slice(2, 2 + a[1])); break;
        case 5: o = n.nodeIntStateIncrement(a[0], sentinel(nx), a.slice(4, 4 + nx), a[1], a.slice(4 + nx, 4 + nx + nv)); break;
        case 34: o = n.loadableStateIncrement(a[0], sentinel(nx), a.slice(4, 4 + nx), a[1], a.slice(4 + nx, 4 + nx + nv)); break;
        case 6: o = n.nodeIntStateGetIncrement(a[0], a.slice(4, 4 + nx), a.slice(4 + nx, 4 + 2 * nx), a[1], sentinel(nv)); break;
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
        case 21: n.setPos(a.slice(0, 3)); break;
        case 22: n.setPosDt(a.slice(0, 3)); break;
        case 23: n.setPosDt2(a.slice(0, 3)); break;
        case 24: n.setMass(a[0]); break;
        case 25: n.setInertia([a.slice(0, 3), a.slice(3, 6), a.slice(6, 9)]); break;
        case 26: n.setX0(a.slice(0, 3), a.slice(3, 7)); break;
        case 27: n.setForce(a.slice(0, 3)); break;
        case 28: n.relax(); break;
        case 29: n.forceToRest(); break;
        case 31: {
            const c = n.counts();
            o = [c.numCoordsPosLevel, c.numCoordsVelLevel, c.numCoordsPosLevelActive, c.numCoordsVelLevelActive,
                c.loadableNumCoordsPosLevel, c.loadableNumCoordsVelLevel, c.numFieldCoords, c.numSubBlocks,
                c.subBlockOffset, c.subBlockSize, c.isSubBlockActive, c.density, c.fixed, c.isAllCoordsActive];
            break;
        }
        case 32: o = n.loadableGetStateBlockPosLevel(a[0], sentinel(a[1])); break;
        case 33: o = n.loadableGetStateBlockVelLevel(a[0], sentinel(a[1])); break;
        case 35: {
            const r = n.computeNF(a.slice(0, 3), sentinel(6), a.slice(3, 9), a[9] !== 0 ? a.slice(10, 17) : undefined);
            o = [...r.qi, r.detJ];
            break;
        }
        case 36: return [n.addAccumulator()];
        case 37: n.accumulateWrench(a[0], a.slice(1, 4)); break;
        case 56: n.accumulateWrench(a[0], [0, 0, 0], a.slice(1, 4)); break;
        case 38: n.emptyAccumulator(a[0]); break;
        case 40: n.setIndex(a[0]); o = [n.index()]; break;
        case 41: { const v = n.loadableGetVariables(); o = [v.length, ...v]; break; }
        case 42: { const v = n.injectVariables(); o = [v.length, ...v]; break; }
        case 43: n.setOffsets(a[0], a[1]); break;
        case 44: o = [n.supportsCheckpoint() ? 1 : 0]; break;
        case 45: {
            const own = n.archiveJSON();
            const saved = n.state();
            n.setPos([9, 9, 9]);
            n.setForce([9, 9, 9]);
            n.readArchive(archive);
            assert.deepEqual(n.state(), saved);
            assert.equal(n.archiveJSON(), own);
            assert.ok(JSON.parse(own).node);
            break;
        }
        case 46: {
            o = n.saveInternalState();
            n.setRotDt([9, 9, 9, 9]);
            n.setRotDt2([9, 9, 9, 9]);
            n.loadInternalState(o);
            o = [...o, ...n.state()];
            break;
        }
        case 50: n.setRot(a.slice(0, 4)); break;
        case 51: n.setRotDt(a.slice(0, 4)); break;
        case 52: n.setRotDt2(a.slice(0, 4)); break;
        case 53: n.setAngVelLocal(a.slice(0, 3)); break;
        case 54: n.setAngAccLocal(a.slice(0, 3)); break;
        case 55: n.setTorque(a.slice(0, 3)); break;
        default: throw new Error(`operation ${op}`);
    }
    return o.length ? o : n.state();
}

let worst = 0;
rows.forEach((row, line) => {
    const [op, nargs] = row;
    const got = run(op, row.slice(2, 2 + nargs));
    const expected = row.slice(2 + nargs);
    assert.equal(got.length, expected.length, `row ${line} op ${op}`);
    got.forEach((g, i) => {
        worst = Math.max(worst, Math.abs(g - expected[i]));
        assert.ok(Math.abs(g - expected[i]) <= TOL, `row ${line} op ${op} entry ${i}: ${g} vs ${expected[i]}`);
    });
});
assert.ok(rows.length > 90);

// Queries of the replayed node.
const st = n.state();
assert.deepEqual(n.pos(), st.slice(0, 3));
assert.deepEqual(n.rot(), st.slice(3, 7));
assert.deepEqual(n.posDt(), st.slice(7, 10));
assert.deepEqual(n.rotDt(), st.slice(10, 14));
assert.deepEqual(n.posDt2(), st.slice(14, 17));
assert.deepEqual(n.rotDt2(), st.slice(17, 21));
assert.deepEqual(n.angVelLocal(), st.slice(21, 24));
assert.deepEqual(n.angAccLocal(), st.slice(24, 27));
assert.deepEqual(n.variables().state, st.slice(27, 33));
assert.equal(n.mass(), st[40]);
assert.deepEqual(n.inertia().flat(), st.slice(41, 50));
assert.deepEqual(n.x0().position, st.slice(50, 53));
assert.deepEqual(n.force(), st.slice(60, 63));
assert.deepEqual(n.torque(), st.slice(63, 66));
assert.equal(n.isFixed(), st[66] === 1);
n.setTotalMass(1.5);
assert.equal(n.totalMass(), 1.5);
assert.equal(n.offsets().length, 2);
const acc = n.addAccumulator();
n.accumulateWrench(acc, [1, 2, 3], [4, 5, 6]);
assert.deepEqual(n.accumulatedWrench(acc), { force: [1, 2, 3], torque: [4, 5, 6] });

// Rejected calls leave the node unchanged.
const before = n.state();
assert.throws(() => n.nodeIntStateGather(1, sentinel(7), 0, sentinel(6)));
assert.throws(() => n.nodeIntStateScatter(0, fill(7, NaN, 0), 0, sentinel(6)));
assert.throws(() => n.nodeIntLoadResidualF(0, sentinel(6), NaN));
assert.throws(() => n.setRot([NaN, 0, 0, 0]));
assert.throws(() => n.setRot([1, 0, 0]));
assert.throws(() => n.setMass(NaN));
assert.throws(() => n.loadInternalState(sentinel(7)));
assert.throws(() => n.accumulateWrench(99, [1, 0, 0]));
assert.throws(() => n.readArchive(archive, "other"));
assert.throws(() => n.readArchive(archive.replace("Torque", "Torques")));
assert.throws(() => n.computeNF([0, 0, 0], sentinel(6), sentinel(6), sentinel(6)));
assert.deepEqual(n.state(), before);

// The node limit: 4096 frame nodes, the next is refused; memory stays small.
set.clear();
for (let i = 0; i < 4096; i++) set.frameNode([i, 0, 0], [1, 0, 0, 0]);
assert.throws(() => set.frameNode([0, 0, 0], [1, 0, 0, 0]));
assert.ok(set.memoryBytes() < 96 * 1024 * 1024);
set.clear();
console.log(`fea_node_rot.mjs: ${rows.length} rows, largest error ${worst.toExponential(2)}`);
