// Prescribed motion of the four RoboSimian limbs with a stationary base.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("rs.urdf", import.meta.url), "utf8");
const robot = await parseUrdf(bytes, text);
// Zero-pose reference computed independently from rs.urdf with SciPy XYZ
// Euler rotations, mass-weighted centers and the parallel-axis theorem.
const home = robot.forward();
const center = [0.015156983603, 0.004004248048, -0.383890025739];
const diagonal = [38.105245331346, 34.705950492603, 26.518853069723];
if (!center.every((x, i) => Math.abs(home.com[i] - x) < 1e-9)
    || !diagonal.every((x, i) => Math.abs(home.inertia[4 * i] - x) < 1e-8)) {
    throw new Error("Unexpected RoboSimian zero-pose center or inertia");
}

const limbs = [1, 2, 3, 4];
const period = 8, omega = 2 * Math.PI / period;
function motion(t) {
    const q = new Map(), rates = new Map();
    for (const limb of limbs) {
        for (let j = 1; j <= 8; j++) {
            // Phase offsets keep the joints moving at different rates, all
            // below the 0.5 rad/s limit in the model.
            const name = `limb${limb}_joint${j}`;
            const phase = omega * t + 0.7 * j + (limb - 1) * Math.PI / 2;
            q.set(name, 0.45 * Math.sin(phase));
            rates.set(name, 0.45 * omega * Math.cos(phase));
        }
    }
    return { q, rates };
}

function difference(before, after, h) {
    const v = after.position.map((p, i) => (p - before.position[i]) / (2 * h));
    // q(t+h) conjugate(q(t-h)) is the rotation in world axes over 2h.
    // Its vector part approaches h times the angular velocity. Align signs
    // to keep the relative rotation on the short arc of the quaternion sphere.
    const [w, x, y, z] = before.rotation;
    const [a, b, c, d] = after.rotation;
    const scale = (w * a + x * b + y * c + z * d < 0 ? -1 : 1) / h;
    return [...v, scale * (b*w - a*x + d*y - c*z),
        scale * (c*w - a*y + b*z - d*x), scale * (d*w - a*z + c*x - b*y)];
}

const h = 1e-5;
let maxLinearError = 0, maxAngularError = 0;
console.log("time_s,link,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,wx_rad_s,wy_rad_s,wz_rad_s," +
    "linear_error_m_s,angular_error_rad_s,mass_kg,com_x_m,com_y_m,com_z_m,ixx_kg_m2,iyy_kg_m2,izz_kg_m2");
for (let i = 0; i <= 80; i++) {
    const t = period * i / 80;
    const { q, rates } = motion(t);
    const before = robot.forward(motion(t - h).q).poses;
    const after = robot.forward(motion(t + h).q).poses;
    const state = robot.forward(q);
    const { mass, com, inertia } = state;
    const moments = [inertia[0], inertia[4], inertia[8]];
    if (!(Math.abs(mass - 124.018746) < 1e-8 && com.every(Number.isFinite)
        && moments.every(x => Number.isFinite(x) && x > 0))) {
        throw new Error("Unexpected RoboSimian mass properties");
    }
    for (const limb of limbs) {
        const link = `limb${limb}_link8`;
        const twist = Array(6).fill(0);
        for (const [joint, column] of state.jacobian(link)) {
            const rate = rates.get(joint) ?? 0;
            for (let k = 0; k < 6; k++) twist[k] += column[k] * rate;
        }
        const estimate = difference(before.get(link), after.get(link), h);
        const error = twist.map((value, k) => value - estimate[k]);
        const linear = Math.hypot(...error.slice(0, 3));
        const angular = Math.hypot(...error.slice(3));
        maxLinearError = Math.max(maxLinearError, linear);
        maxAngularError = Math.max(maxAngularError, angular);
        console.log([t, link, ...state.poses.get(link).position, ...twist, linear, angular,
            mass, ...com, ...moments].join(","));
    }
}
console.error(JSON.stringify({ robot: robot.name, links: robot.links.size, maxLinearError, maxAngularError }));
if (!(maxLinearError < 1e-7 && maxAngularError < 1e-7)) {
    throw new Error("RoboSimian Jacobian disagrees with centered pose differences");
}
