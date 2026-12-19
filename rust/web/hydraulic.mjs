// Extend and retract a two-chamber cylinder lifting a spring-loaded mass.
// Positive stroke points upward. The valve command changes sign at 0.12 s.
import { readFile } from "node:fs/promises";
import { createHydraulic } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const model = await createHydraulic(bytes, { throttle: false });
const mass = 150;
const load = { mass, force: -mass * 9.81, stiffness: 1e5, damping: 4000 };
const dt = 0.0001, reversal = 1200;
const amplitude = 0.6;
const pistonArea = Math.PI * 0.08 ** 2 / 4;
const annulusArea = pistonArea - Math.PI * 0.035 ** 2 / 4;
const decay = t => Math.exp(-2 * Math.PI * 35 * t);
function exactSpool(i) {
    // First-order 35 Hz valve in ChHydraulicCircuit.cpp, initially centered.
    const rise = t => amplitude * (1 - decay(t));
    if (i <= reversal) return rise(i * dt);
    return -amplitude + (rise(reversal * dt) + amplitude) * decay((i - reversal) * dt);
}

let state = model.initial(), refined = model.initial();
let spoolError = 0, strokeError = 0, speedError = 0, pressureError = 0;
let impulse = 0, momentumError = 0, startForce, midForce;
let atReversal;
console.log("time_s,command,spool,analytic_spool,stroke_m,speed_m_s,piston_Pa,rod_Pa," +
    "piston_flow_m3_s,rod_flow_m3_s,cylinder_force_N,refined_stroke_m");
for (let i = 0; i <= 2800; i++) {
    const command = i < reversal ? amplitude : -amplitude;
    const { spool, stroke, speed, pressure: [piston, rod] } = state;
    const expected = exactSpool(i);
    const { force, flows } = model.evaluate(state, command);
    if (i === reversal) atReversal = { stroke, speed };
    // These bounds apply to this maneuver, away from both end dampers.
    if (!(Math.abs(stroke) < 0.142 && Math.abs(spool) <= 1 &&
        Math.min(piston, rod) > 0 && Math.max(piston, rod) < 7.6e6)) {
        throw new Error(`Cylinder left its operating range at step ${i}`);
    }
    // Independently reconstruct the net force from the chamber pressures,
    // cylinder drag and load. Integrate pairs of steps with Simpson's rule.
    const thrust = piston * pistonArea - rod * annulusArea - 1e5 * speed;
    if (!(Math.abs(thrust - force) < 1e-8)) throw new Error("Cylinder force disagrees with pressure thrust and drag");
    const net = thrust + load.force - load.stiffness * stroke - load.damping * speed;
    if (i % 2 === 0) {
        if (i > 0) impulse += dt * (startForce + 4 * midForce + net) / 3;
        momentumError = Math.max(momentumError, Math.abs(impulse - mass * speed));
        startForce = net;
    } else {
        midForce = net;
    }
    spoolError = Math.max(spoolError, Math.abs(spool - expected));
    strokeError = Math.max(strokeError, Math.abs(stroke - refined.stroke));
    speedError = Math.max(speedError, Math.abs(speed - refined.speed));
    pressureError = Math.max(pressureError, Math.abs(piston - refined.pressure[0]),
        Math.abs(rod - refined.pressure[1]));
    if (i % 10 === 0) {
        console.log([i * dt, command, spool, expected, stroke, speed, piston, rod,
            ...flows, force, refined.stroke].join(","));
    }
    if (i === 2800) break;
    state = model.step(state, command, dt, load);
    // Keep the command constant across both half steps, including reversal.
    refined = model.step(refined, command, dt / 2, load);
    refined = model.step(refined, command, dt / 2, load);
}
console.error(JSON.stringify({ atReversal, finalStroke: state.stroke,
    spoolError, strokeError, speedError, pressureError, momentumError }));
if (!(atReversal.stroke > 0.001 && atReversal.speed > 0 && state.stroke < atReversal.stroke - 0.001
    && state.speed < 0 && spoolError < 1e-8 && strokeError < 1e-9 && speedError < 1e-7
    && pressureError < 20 && momentumError < 1e-5)) {
    throw new Error("Actuator reversal, valve response or time-step refinement check failed");
}
