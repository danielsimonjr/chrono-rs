// A damped Duffing oscillator with a manufactured sinusoidal trajectory.
// The cubic spring contributes nearly as much force as the linear spring
// at peak displacement, so the motion exercises the nonlinear solve.
import { readFile } from "node:fs/promises";
import { createSpringNetwork } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const mass = 1.5, stiffness = 80, cubic = 12000, damping = 1.6;
const amplitude = 0.08, omega = 2 * Math.PI, tolerance = 1e-10;
const model = await createSpringNetwork(bytes, {
    masses: [mass], springs: [{ a: 0, b: null, stiffness, cubic, damping }],
    hhtAlpha: -0.2, tolerance,
});

// Substitute x(t) into m x'' + c x' + k x + k3 x³ to prescribe the load
// independently of the computed displacement and velocity.
function target(t) {
    const x = amplitude * Math.sin(omega * t);
    const v = amplitude * omega * Math.cos(omega * t);
    const load = (stiffness - mass * omega ** 2) * x + damping * v + cubic * x ** 3;
    return { x, v, load };
}

function run(stepsPerPeriod, output) {
    const dt = 1 / stepsPerPeriod;
    const start = target(0);
    model.initialize({ displacement: [start.x], velocity: [start.v], load: [start.load] });
    let positionError = 0, speedError = 0, maxResidual = 0, maxIterations = 0;
    for (let i = 0; i <= 2 * stepsPerPeriod; i++) {
        const exact = target(i * dt);
        if (i) model.step(dt, [exact.load]);
        const { time, displacement: [x], velocity: [v], iterations, residual } = model.state();
        if (!(Math.abs(time - i * dt) < 1e-12)) throw new Error("Unexpected oscillator time");
        positionError = Math.max(positionError, Math.abs(x - exact.x));
        speedError = Math.max(speedError, Math.abs(v - exact.v));
        maxResidual = Math.max(maxResidual, Math.abs(residual));
        maxIterations = Math.max(maxIterations, iterations);
        if (output) console.log([time, exact.load, x, exact.x, v, exact.v, iterations, residual].join(","));
    }
    return { dt, positionError, speedError, maxResidual, maxIterations };
}

console.log("time_s,load_N,stroke_m,exact_stroke_m,speed_m_s,exact_speed_m_s,iterations,residual_N");
const results = [run(80, false), run(160, false), run(320, true)];
for (const [i, current] of results.entries()) {
    const order = key => i ? Math.log2(results[i - 1][key] / current[key]) : null;
    const positionOrder = order("positionError"), speedOrder = order("speedError");
    console.error(JSON.stringify({ ...current, positionOrder, speedOrder }));
    if (!(current.maxResidual <= tolerance && current.maxIterations > 0
        && (!i || (Math.abs(positionOrder - 2) < 0.1 && Math.abs(speedOrder - 2) < 0.1)))) {
        throw new Error("Duffing residual or second-order convergence check failed");
    }
}
if (!(results[2].positionError < 6e-6 && results[2].speedError < 6e-5)) {
    throw new Error("Fine trajectory exceeds Duffing displacement or velocity tolerance");
}
