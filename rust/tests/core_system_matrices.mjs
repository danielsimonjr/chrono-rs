// ChSystem::GetMassMatrix, GetStiffnessMatrix, GetDampingMatrix, GetConstraintJacobianMatrix and WriteSystemMatrices
// through Wasm: the same table as core_system_matrices.rs (core-system-matrices.csv), with the same tolerance.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-system-matrices.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Absolute tolerance of the getters, as in the native replay.
const TOLERANCE = 1e-14;
const sys = await createSystem(module, [0, -9.81, 0]);
const quat = (angle, axis) => {
    const n = Math.hypot(...axis), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s];
};
const rotate = (q, v) => {
    const [w, x, y, z] = q;
    const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
    return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2],
        v[2] + w * t[2] + x * t[1] - y * t[0]];
};
const add = (a, b) => a.map((v, i) => v + b[i]);

function scene(moved) {
    sys.reset([0, -9.81, 0]);
    sys.setJointSolver("psor");
    sys.setSleepingAllowed(true);
    sys.addBody({ fixed: true });
    const qa = quat(0.3, [1, 2, 3]);
    sys.addBody({ mass: 2, position: [1, 0.5, 0], inertia: [0.4, 0.7, 1.1] });
    sys.setOrientation(1, qa);
    sys.addBody({ mass: 1.5, position: [2, 0, 0.5], inertia: [0.2, 0.3, 0.4] });
    sys.setVelocity(2, [0, 0, 0.5]);
    sys.addBody({ mass: 1, position: [5, 0, 0] });
    sys.addDistanceLink(0, 1, [0, 1, 0], add([1, 0.5, 0], rotate(qa, [-0.2, 0.1, 0])));
    sys.addDistanceLink(1, 2, add([1, 0.5, 0], rotate(qa, [0.1, 0, 0.05])), [2, 0, 0.5]);
    sys.addTsda(0, 2, [2, 1, 0], [0, 0, 0], JSON.stringify({ "Free Length": 0, "Spring Coefficient": 50,
        "Damping Coefficient": 0.5 }));
    sys.setAsleep(3, true);
    if (moved) {
        sys.setPosition(1, [1.1, 0.4, 0.1]);
        sys.setOrientation(1, quat(0.5, [0, 1, 1]));
        sys.setPosition(2, [2.2, -0.1, 0.6]);
    }
}

let peak = 0;
for (const [id, moved] of [[0, false], [1, true]]) {
    scene(moved);
    const mine = rows.filter(r => r[0] === id);
    const size = mine.find(r => r[1] === -1);
    const files = sys.writeSystemMatrices();
    ["M", "K", "R", "Cq"].forEach((name, k) => {
        const m = sys.systemMatrix(name);
        assert.equal(m.cols, size[2]);
        assert.equal(m.rows, k === 3 ? size[3] : size[2]);
        const got = m.entries.filter(e => e[2] !== 0);
        const expected = mine.filter(r => r[1] === k);
        assert.equal(got.length, expected.length, `scene ${id} matrix ${name}`);
        got.forEach((g, i) => {
            assert.deepEqual(g.slice(0, 2), expected[i].slice(2, 4));
            const error = Math.abs(g[2] - expected[i][4]);
            peak = Math.max(peak, error);
            assert.ok(error <= TOLERANCE, `scene ${id} ${name} ${g} vs ${expected[i][4]}`);
        });
        const lines = files[`_${name}.dat`].split("\n").filter(Boolean).map(l => l.split(" ").map(Number));
        const written = mine.filter(r => r[1] === k + 4);
        assert.equal(lines.length, written.length, `scene ${id} file ${name}`);
        lines.forEach((l, i) => {
            assert.deepEqual(l.slice(0, 2), written[i].slice(2, 4));
            assert.ok(Math.abs(l[2] - written[i][4]) <= 1e-12 * Math.max(Math.abs(written[i][4]), 1));
        });
    });
}
// The text format of the C++ file, and the refusals: an unknown name, a joint without a rod row.
assert.match(sys.writeSystemMatrices({ K: false, R: false, Cq: false })["_M.dat"], /^1 1 2\.000000000000e\+00\n/);
assert.deepEqual(Object.keys(sys.writeSystemMatrices({ M: false, Cq: false })), ["_K.dat", "_R.dat"]);
assert.throws(() => sys.systemMatrix("Q"));
assert.throws(() => sys.writeSystemMatrices({ M: 1 }));
sys.addRevolute(0, 1, [0, 0, 0], [0, 0, 1]);
// The mass matrix does not depend on the joints.
assert.throws(() => sys.systemMatrix("Cq"));
assert.throws(() => sys.writeSystemMatrices());
assert.equal(sys.systemMatrix("M").rows, 12);
console.log(`system matrices: ${rows.length} rows, largest error ${peak.toExponential(2)}`);
