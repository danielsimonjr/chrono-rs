// Free-floating RoboSimian. An internal shoulder torque turns the base but
// cannot deflect the center of mass from its gravity-only trajectory.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("rs.urdf", import.meta.url), "utf8");
const robot = await parseUrdf(bytes, text);
const shoulder = "limb1_joint2";
const gravity = [0, 0, -9.81], launch = [1.2, -0.3, 0.8];
const dt = 0.005;
let root = { position: [2, -1, 3], rotation: [1, 0, 0, 0] };
let linear = [...launch], angular = [0, 0, 0];
let position = new Map(), velocity = new Map();
let state = robot.forward(position, root);
const start = state.com;
const distance = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));

// The first three rows of M times generalized velocity give total world
// linear momentum, including the motion of the limb relative to the base.
function momentumCheck(state, linear, angular, velocity) {
    const matrix = state.floatingMassMatrix();
    const rates = [...linear, ...angular, ...Array.from(robot.joints.keys(), name => velocity.get(name))];
    const momentum = i => rates.reduce((sum, rate, j) =>
        sum + matrix[i * rates.length + j] * rate, 0);
    const centerVelocity = [0, 1, 2].map(i => momentum(i) / state.mass);
    // Shift to the translating COM frame so the angular momentum in rows
    // 3..5 is independent of the reference point. It should remain zero.
    for (let i = 0; i < 3; i++) rates[i] -= centerVelocity[i];
    return { centerVelocity, angularMomentum: Math.hypot(...[3, 4, 5].map(momentum)) };
}

let maxPositionError = 0, maxVelocityError = 0, maxMomentum = 0, peakSpin = 0, excursion = 0;
console.log("time_s,shoulder_Nm,shoulder_rad,base_spin_rad_s,com_x_m,com_y_m,com_z_m," +
    "expected_x_m,expected_y_m,expected_z_m,position_error_m,velocity_error_m_s,angular_momentum_kg_m2_s");
for (let i = 1; i <= 100; i++) {
    const torque = i <= 40 ? 14 : 0;
    const effort = new Map([[shoulder, torque]]);
    ({ root, linear, angular, position, velocity } =
        state.stepFloating(dt, { velocity, effort, gravity, linear, angular }));
    state = robot.forward(position, root);
    const t = i * dt;
    // Summing the post-step velocities gives t(t + dt)/2 instead of t²/2.
    const expected = start.map((x, k) => x + t * launch[k] + 0.5 * gravity[k] * t * (t + dt));
    const expectedVelocity = launch.map((v, k) => v + gravity[k] * t);
    const positionError = distance(state.com, expected);
    const { centerVelocity, angularMomentum } = momentumCheck(state, linear, angular, velocity);
    const velocityError = distance(centerVelocity, expectedVelocity);
    const spin = Math.hypot(...angular);
    const angle = position.get(shoulder);
    peakSpin = Math.max(peakSpin, spin);
    excursion = Math.max(excursion, Math.abs(angle));
    maxPositionError = Math.max(maxPositionError, positionError);
    maxVelocityError = Math.max(maxVelocityError, velocityError);
    maxMomentum = Math.max(maxMomentum, angularMomentum);
    console.log([t, torque, angle, spin, ...state.com, ...expected,
        positionError, velocityError, angularMomentum].join(","));
}
console.error(JSON.stringify({ peakSpin, excursion, maxPositionError, maxVelocityError, maxMomentum }));
// Integrating a rotating multibody system in generalized coordinates
// introduces first-order drift even after accounting for the gravity step.
if (!(peakSpin > 1e-3 && excursion > 1e-3 &&
    maxPositionError < 0.001 * dt && maxVelocityError < 0.01 * dt && maxMomentum < dt)) {
    throw new Error("Unexpected base reaction or center-of-mass trajectory");
}
