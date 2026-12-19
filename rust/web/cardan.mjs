// One revolution of the Cardan joint in src/demos/mbs/demo_MBS_ujoint.cpp.
// The input motor drives the two shafts through their perpendicular cross pins.
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const system = await createSystem(bytes);
const bend = Math.PI / 6;
const c = Math.cos(bend), s = Math.sin(bend);
const inputAxis = [0, 0, 1], outputAxis = [0, -s, c];
const inputCenter = [0, 0, -2], outputCenter = [0, -2 * s, 2 * c];
const ground = system.addBody({ fixed: true });
const input = system.addBody({ position: inputCenter });
const output = system.addBody({ position: outputCenter });
system.setOrientation(output, [Math.cos(bend / 2), Math.sin(bend / 2), 0, 0]);
for (const shaft of [input, output]) system.setInertia(shaft, [1, 1, 0.2]);

const speed = 1;
system.addRevolute(ground, input, inputCenter, inputAxis);
system.addRotationMotor(ground, input, inputAxis, speed);
// The joint fixes the output shaft's inner end. Guiding its center on the
// output axis supplies the two remaining transverse support constraints.
system.addGuide(output, outputAxis);
system.addUniversal(input, output, [0, 0, 0], [1, 0, 0], [0, c, s]);

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const steps = 4096;
const dt = 2 * Math.PI / (steps * speed);
let maxRatioError = 0, maxPinError = 0, maxGap = 0;
console.log("time_s,input_angle_rad,input_rad_s,output_rad_s,speed_ratio,analytic_ratio,ratio_error,pin_dot,gap_m");
for (let i = 1; i <= steps; i++) {
    system.step(dt);
    const theta = speed * system.time;
    const omegaIn = dot(system.state(input).angularVelocity, inputAxis);
    const omegaOut = dot(system.state(output).angularVelocity, outputAxis);
    // Pin orthogonality gives tan(output angle) = cos(bend) tan(theta).
    // Differentiating yields the instantaneous speed ratio without a pole
    // at quarter turns.
    const expected = c / (1 - (s * Math.sin(theta)) ** 2);
    const ratio = omegaOut / omegaIn;
    const error = ratio - expected;
    const pinDot = dot(system.directionToWorld(input, [1, 0, 0]),
        system.directionToWorld(output, [0, 1, 0]));
    const a = system.pointToWorld(input, [0, 0, 2]);
    const b = system.pointToWorld(output, [0, 0, -2]);
    const gap = Math.hypot(...a.map((x, j) => x - b[j]));
    if (!(Math.abs(omegaIn - speed) < 1e-8)) throw new Error("Input motor lost speed");
    maxRatioError = Math.max(maxRatioError, Math.abs(error));
    maxPinError = Math.max(maxPinError, Math.abs(pinDot));
    maxGap = Math.max(maxGap, gap);
    if (i % 16 === 0) {
        console.log([system.time, theta, omegaIn, omegaOut, ratio, expected, error, pinDot, gap]
            .map(x => x.toFixed(10)).join(","));
    }
}
console.error(JSON.stringify({ maxRatioError, maxPinError, maxGap }));
if (!(maxRatioError < 1e-3 && maxPinError < 1e-6 && maxGap < 1e-7)) {
    throw new Error("Cardan speed or joint geometry exceeded tolerance");
}
