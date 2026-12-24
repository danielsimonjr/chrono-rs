// ChSystem::SetTimestepperType through Wasm: the same table as core_system_timestepper.rs (core-system-timestepper.csv).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-system-timestepper.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 280);
// Absolute tolerance, as in the native replay.
const TOLERANCE = 1e-11;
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

function scene(kind, type) {
    sys.reset([0, -9.81, 0]);
    sys.setTimestepperType(type);
    sys.addBody({ fixed: true });
    const position = kind === 2 ? [0, -1, 0] : [1, 0.5, 0];
    sys.addBody({ mass: kind === 0 ? 2 : 1.5, position,
        inertia: kind === 0 ? [0.4, 0.7, 1.1] : [0.2, 0.3, 0.4] });
    sys.setOrientation(1, rotation);
    sys.setVelocity(1, kind === 0 ? [1, 0.5, 0] : [0, 0, 0.5]);
    sys.setAngularVelocity(1, [1.5, -2, 3]);
    if (kind === 1) {
        const anchor = rotate(rotation, [-0.2, 0.1, 0]).map((v, i) => v + position[i]);
        sys.addDistanceLink(0, 1, [0, 0, 0], anchor);
    } else if (kind === 2) {
        sys.addTsda(0, 1, [0, 0, 0], [0.1, 0, 0.05], JSON.stringify({
            "Free Length": 0.8, "Spring Coefficient": 50, "Damping Coefficient": 0.5 }));
    }
}

let peak = 0, current = "";
for (const row of rows) {
    const [kind, id, step] = row;
    if (current !== `${kind},${id}`) {
        assert.equal(step, 1);
        current = `${kind},${id}`;
        scene(kind, names[id]);
        assert.equal(sys.timestepperType(), names[id]);
    }
    sys.step(0.01);
    const s = sys.state(1);
    const got = [sys.time, ...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity,
        ...sys.acceleration(1), ...sys.angularAcceleration(1)];
    got.forEach((g, i) => {
        const error = Math.abs(g - row[3 + i]);
        peak = Math.max(peak, error);
        assert.ok(error <= TOLERANCE, `scene ${kind} type ${id} step ${step} column ${i}: ${g} vs ${row[3 + i]}`);
    });
}

// The switch of ChSystem.cpp: CUSTOM keeps the type, the first-order explicit and semi-implicit types throw.
scene(0, "HEUN");
sys.setTimestepperType("CUSTOM");
assert.equal(sys.timestepperType(), "HEUN");
for (const refused of ["EULER_EXPLICIT_I", "EULER_SEMI_IMPLICIT", "BOGUS"]) {
    assert.throws(() => sys.setTimestepperType(refused), RangeError);
    assert.equal(sys.timestepperType(), "HEUN");
}
// An implicit type refuses a contact pair, as the explicit types do, with the state unchanged
// (core_system_implicit.mjs replays the implicit types).
scene(0, "HHT");
sys.addBody({ mass: 1, position: [1, 0.5, 0], radius: 0.5 });
sys.addBody({ mass: 1, position: [1, 1.2, 0], radius: 0.5 });
const before = sys.state(2);
assert.throws(() => sys.step(0.01));
assert.deepEqual(sys.state(2), before);
assert.equal(sys.time, 0);
console.log(`system timestepper: ${rows.length} rows, largest error ${peak.toExponential(2)}`);
