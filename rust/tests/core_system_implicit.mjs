// The implicit types of ChSystem::SetTimestepperType through Wasm: the same table as core_system_implicit.rs
// (core-system-implicit.csv), with the same tolerances.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSpringNetwork, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-system-implicit.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 423);
// Absolute tolerances, declared before the comparison, as in the native replay: 1e-11 for every column but the
// accelerations of the rod scenes 1 and 3, which carry the rounding of the saddle solve (sparse LU against Eigen's
// sparse QR) through the Newton corrections.
const TOLERANCE = 1e-11;
const ROD_ACCELERATION_TOLERANCE = 1e-9;
const names = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT", "RUNGE_KUTTA", "HEUN", "LEAPFROG",
    "EULER_IMPLICIT", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED", "TRAPEZOIDAL",
    "TRAPEZOIDAL_LINEARIZED", "NEWMARK", "HHT", "CUSTOM"];
const sys = await createSystem(module, [0, -9.81, 0]);
const half = 0.15, n = Math.sqrt(14);
const rotation = [Math.cos(half), Math.sin(half) / n, 2 * Math.sin(half) / n, 3 * Math.sin(half) / n];
const rotate = (q, v) => {
    const [w, x, y, z] = q;
    const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
    return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2],
        v[2] + w * t[2] + x * t[1] - y * t[0]];
};
const stepSize = kind => kind === 3 ? 0.02 : 0.01;

function scene(kind, type) {
    sys.reset([0, -9.81, 0]);
    // ChSolverPSOR, the solver of scenes 0 and 2, ignores the mass factor of HHT; scenes 1 and 3 use a direct solver.
    sys.setCompiledQuirks({ psorMassFactor: true });
    if (kind === 1 || kind === 3) sys.setJointSolver("psor");
    sys.addBody({ fixed: true });
    const position = kind === 2 ? [0, -1, 0] : [1, 0.5, 0];
    sys.addBody({ mass: kind === 0 ? 2 : 1.5, position,
        inertia: kind === 0 ? [0.4, 0.7, 1.1] : [0.2, 0.3, 0.4] });
    sys.setOrientation(1, rotation);
    sys.setVelocity(1, kind === 0 ? [1, 0.5, 0] : [0, 0, 0.5]);
    sys.setAngularVelocity(1, [1.5, -2, 3]);
    if (kind === 1 || kind === 3) {
        const anchor = rotate(rotation, [-0.2, 0.1, 0]).map((v, i) => v + position[i]);
        sys.addDistanceLink(0, 1, [0, 0, 0], anchor);
    } else if (kind === 2) {
        sys.addTsda(0, 1, [0, 0, 0], [0.1, 0, 0.05], JSON.stringify({
            "Free Length": 0.8, "Spring Coefficient": 50, "Damping Coefficient": 0.5 }));
    }
    // Scenes 1 to 3 take one EULER_IMPLICIT_LINEARIZED step first, then switch to the type.
    if (kind !== 0) sys.step(stepSize(kind));
    sys.setTimestepperType(type);
    if (kind === 3) {
        const parameters = type === "HHT" ? { alpha: -0.3 } : type === "NEWMARK" ? { gamma: 0.5, beta: 0.25 } : {};
        sys.setImplicitStepper({ maxIterations: 3, relativeTolerance: 1e-6, stateTolerance: 1e-6,
            multiplierTolerance: 1e-6, ...parameters });
    }
}

const snapshot = () => JSON.stringify([sys.time, sys.state(1), sys.acceleration(1), sys.implicitStepper()]);
let peak = 0, rodPeak = 0, failures = 0, current = "";
for (const row of rows) {
    const [kind, id, step] = row;
    if (current !== `${kind},${id}`) {
        assert.equal(step, 1);
        current = `${kind},${id}`;
        scene(kind, names[id]);
        assert.equal(sys.timestepperType(), names[id]);
    }
    if (row.length === 4) {
        // C++ throws at the smallest HHT step size: the step fails with the state unchanged.
        const before = snapshot();
        assert.throws(() => sys.step(stepSize(kind)));
        assert.equal(snapshot(), before);
        failures++;
        continue;
    }
    sys.step(stepSize(kind));
    const s = sys.state(1), t = sys.implicitStepper();
    const got = [sys.time, t.stepIterations, t.stepSetups, t.stepSolves, t.iterations, t.setups, t.solves,
        t.terminated, ...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity,
        ...sys.acceleration(1), ...sys.angularAcceleration(1)];
    assert.equal(got.length + 3, row.length);
    got.forEach((g, i) => {
        const error = Math.abs(g - row[3 + i]);
        const acceleration = i >= 21 && (kind === 1 || kind === 3);
        if (acceleration) rodPeak = Math.max(rodPeak, error); else peak = Math.max(peak, error);
        const bound = acceleration ? ROD_ACCELERATION_TOLERANCE : TOLERANCE;
        assert.ok(error <= bound, `scene ${kind} type ${id} step ${step} column ${i}: ${g} vs ${row[3 + i]}`);
    });
}
assert.equal(failures, 3);

// Unit-speed endpoint and controller continuation checks from core-system-implicit.sh.
for (const stepControl of [false, true]) {
    for (const [warmup, dt, solves, following] of [
        [1, 0.025, 3, 0.01], [1, 0.020, 2, 0.01], [5, 0.002, 1, 0.002],
        [5, 0.025, 2, 0.02], [5, 0.020, 1, 0.02],
    ]) {
        sys.reset([0, 0, 0]);
        sys.addBody({ mass: 1 });
        sys.setVelocity(0, [1, 0, 0]);
        sys.setTimestepperType("HHT");
        sys.setImplicitStepper({ stepControl });
        for (let i = 0; i < warmup; ++i) sys.step(0.01);
        let target = warmup * 0.01;
        for (const [interval, expected] of [[dt, solves], [following, 1]]) {
            target += interval;
            sys.step(interval);
            assert.ok(Math.abs(sys.time - target) < 1e-12);
            assert.ok(Math.abs(sys.state(0).position[0] - target) < 1e-12);
            assert.ok(Math.abs(sys.state(0).velocity[0] - 1) < 1e-12);
            assert.equal(sys.implicitStepper().stepSolves, stepControl ? expected : 1);
        }
    }
}

// CheckGrowth in core-system-implicit.sh, including the shared nonlinear controller.
for (const [first, minStep, increaseFactor, warmup, expected] of [
    [1e-10, 1e-10, 2, 5, [12, 6, 3, 3]],
    [0.001, 0.001, 2, 5, [12, 6, 3, 3]],
    [0.001, 0.0005, 2, 5, [12, 6, 3, 3]],
    [0.001, 0.001, 1.5, 5, [16, 11, 8, 5]],
    [0.001, 0.00025, 1.5, 5, [16, 11, 8, 5]],
    [0.001, 0.001, 2, 4, [24, 12, 6, 3]],
    [0.001, 0.001, 2, 6, [12, 6, 3, 3]],
]) {
    sys.reset([0, 0, 0]);
    sys.addBody({ mass: 1 });
    sys.setVelocity(0, [1, 0, 0]);
    sys.setTimestepperType("HHT");
    sys.setImplicitStepper({ stepControl: true, minStep, increaseFactor });
    const net = await createSpringNetwork(module, { masses: [1], springs: [] });
    net.initialize({ velocity: [1] });
    let control = { minStep, policy: { increaseFactor } };
    for (let i = 0; i < warmup; ++i) {
        sys.step(first);
        control = net.stepControlled(first, [0], control);
    }
    let target = warmup * first;
    for (const solves of expected) {
        target += 24 * first;
        sys.step(24 * first);
        control = net.stepControlled(24 * first, [0], control);
        assert.equal(sys.implicitStepper().stepSolves, solves);
        assert.deepEqual([control.accepted, control.rejected], [solves, 0]);
        assert.ok(Math.abs(sys.time - target) < 1e-12);
        assert.ok(Math.abs(sys.state(0).position[0] - target) < 1e-12);
        assert.ok(Math.abs(sys.state(0).velocity[0] - 1) < 1e-12);
        assert.ok(Math.abs(net.state().time - target) < 1e-12);
        assert.ok(Math.abs(net.state().displacement[0] - target) < 1e-12);
        assert.ok(Math.abs(net.state().velocity[0] - 1) < 1e-12);
    }
}

// The same type keeps its stepper; another type makes a new one with the C++ defaults.
scene(1, "HHT");
sys.step(0.01);
const counted = sys.implicitStepper();
assert.equal(counted.alpha, -0.2);
assert.equal(counted.maxIterations, 4);
assert.equal(counted.jacobianUpdate, "EVERY_STEP");
sys.setTimestepperType("HHT");
assert.deepEqual(sys.implicitStepper(), counted);
sys.setTimestepperType("NEWMARK");
const newmark = sys.implicitStepper();
assert.deepEqual([newmark.gamma, newmark.beta, newmark.maxIterations, newmark.iterations], [0.6, 0.3, 6, 0]);
// Refused settings leave the stepper unchanged.
for (const bad of [{ gamma: 0.4 }, { beta: 0 }, { alpha: -0.2 }, { maxIterations: 0 }, { maxIterations: 1001 },
    { stateTolerance: -1 }, { jacobianUpdate: "SOMETIMES" }, { verbose: 1 }, { iterations: 5 }, { bogus: 1 }]) {
    assert.throws(() => sys.setImplicitStepper(bad), JSON.stringify(bad));
    assert.deepEqual(sys.implicitStepper(), newmark);
}
sys.setImplicitStepper({ maxIterations: 1000, jacobianUpdate: "EVERY_ITERATION", verbose: true });
assert.equal(sys.implicitStepper().maxIterations, 1000);
assert.equal(sys.implicitStepper().jacobianUpdate, "EVERY_ITERATION");
sys.setTimestepperType("EULER_IMPLICIT_LINEARIZED");
assert.equal(sys.implicitStepper(), null);
assert.throws(() => sys.setImplicitStepper({}));
assert.throws(() => sys.setCompiledQuirks({ psorMassFactor: 1 }));
console.log(`system implicit timestepper: ${rows.length} rows, largest error ${peak.toExponential(2)}, ` +
    `rod accelerations ${rodPeak.toExponential(2)}`);
