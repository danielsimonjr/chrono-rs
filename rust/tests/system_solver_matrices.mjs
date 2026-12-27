// ChSystem::EnableSolverMatrixWrite through Wasm, as system_solver_matrices.rs: the files of each step against those of
// system-solver-matrices.txt, the names exactly and the numbers to 1e-11 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const parts = (await readFile(new URL("system-solver-matrices.txt", import.meta.url), "utf8")).split("scene ").slice(1);
const reference = (id, step) => Object.fromEntries(parts.filter(p => p.startsWith(`${id} step ${step} file `)).map(p => {
    const end = p.indexOf("\n");
    return [p.slice(0, end).split(" ")[4], p.slice(end + 1)];
}));
async function scene(id) {
    const world = await createSystem(module, [0.5, 0, -9.81]);
    const ground = world.addBody({ mass: 1, inertia: [1, 1, 1], fixed: true });
    const a = world.addBody({ mass: 2, inertia: [0.2, 0.3, 0.4], position: [1, 0, 0] });
    const s = Math.sin(0.15) / Math.sqrt(14), q = [Math.cos(0.15), s, 2 * s, 3 * s];
    const rotate = ([w, x, y, z], v) => {
        const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
        return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2], v[2] + w * t[2] + x * t[1] - y * t[0]];
    };
    const spin = rotate(q, [0.4, 0.5, -0.6]);
    world.setOrientation(a, q);
    const b = world.addBody({ mass: 3, inertia: [0.5, 0.6, 0.7], position: [2, 0, 0.2] });
    if (id !== 2) {
        // The joint holds the point (0, 0.1, 0) of the moved body at the origin, 0.1 m away.
        world.addLockSpherical(a, ground, [0, 0, 0]);
        world.addDistance(a, b, 1.05);
    }
    world.setPosition(a, [1, 0.1, 0]);
    world.setVelocity(a, [0.1, -0.2, 0.3]);
    world.setAngularVelocity(a, spin);
    world.addSpring(ground, b, 1.5, 100, 5);
    // The iterative solver of the reference.
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 100000, tolerance: 1e-14 });
    return world;
}
let largest = 0;
for (let id = 0; id < 3; id++) {
    const world = await scene(id);
    assert.equal(world.solverMatrixWrite(), null);
    const files = id === 1 ? "direct" : "iterative";
    world.enableSolverMatrixWrite(files);
    assert.equal(world.solverMatrixWrite(), files);
    assert.deepEqual(world.solverMatrixFiles(), {});
    for (const step of [1, 2]) {
        world.step(0.01);
        const own = world.solverMatrixFiles(), cpp = reference(id, step);
        assert.equal(Object.keys(cpp).length, id === 1 ? 16 : 7);
        assert.deepEqual(Object.keys(own), Object.keys(cpp));
        for (const [name, text] of Object.entries(cpp)) {
            // The numbers by their position: the row and column in a matrix, the line in a vector.
            const [x, y] = [own[name], text].map(t => new Map(t.trimEnd().split("\n").map((line, i) => {
                const at = line.lastIndexOf(" ");
                return [at < 0 ? `${i}` : line.slice(0, at), Number(line.slice(at + 1))];
            })));
            for (const key of new Set([...x.keys(), ...y.keys()])) {
                const error = Math.abs((x.get(key) ?? 0) - (y.get(key) ?? 0));
                // An entry of one file only is a product that is zero but for rounding.
                assert.ok(error <= (x.has(key) && y.has(key) ? 1e-11 : 1e-15), `${name} ${key}: ${x.get(key)} ${y.get(key)}`);
                largest = Math.max(largest, error);
            }
        }
    }
    assert.throws(() => world.enableSolverMatrixWrite("sparse"), RangeError);
    world.enableSolverMatrixWrite(null);
    assert.equal(world.solverMatrixWrite(), null);
    world.step(0.01);
    assert.deepEqual(world.solverMatrixFiles(), {});
}
// ChSystem::Clear keeps the write and the count of the steps.
const cleared = await createSystem(module, [0, 0, 1]);
cleared.enableSolverMatrixWrite("iterative");
for (const n of [1, 2]) {
    cleared.addBody({});
    cleared.step(0.01);
    assert.ok(`solve_${n}_0_rhs.dat` in cleared.solverMatrixFiles());
    cleared.clear();
    assert.equal(cleared.solverMatrixWrite(), "iterative");
}
// The problem of a step with contacts is not available.
const world = await createSystem(module, [0, 0, 0]);
for (const x of [0, 0.9]) world.addBody({ radius: 0.5, position: [x, 0, 0] });
world.enableSolverMatrixWrite("direct");
world.step(0.01);
assert.throws(() => world.solverMatrixFiles(), RangeError);
// Nor that of a step with more than 16384 unknowns, 6 for each body.
for (const [bodies, held] of [[2730, true], [2731, false]]) {
    const large = await createSystem(module, [0, 0, 0]);
    for (let i = 0; i < bodies; i++) large.addBody({ position: [i, 0, 0] });
    large.enableSolverMatrixWrite("direct");
    large.step(0.01);
    if (held) assert.equal(large.solverMatrixFiles()["solve_1_0_rhs.dat"].trimEnd().split("\n").length, 6 * bodies);
    else assert.throws(() => large.solverMatrixFiles(), RangeError);
}
console.log(`solver matrices: 3 scenes, largest error ${largest}`);
