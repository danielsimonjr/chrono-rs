// Two unequal sliders share a fixed rail. The only force along the rail
// comes from the selected pair of spherical collision shapes.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const radius = 0.05, massA = 1, massB = 2;
function slider(name, mass) {
    const inertia = 0.4 * mass * radius ** 2;
    return `
    <link name="${name}">
        <inertial>
            <mass value="${mass}"/>
            <inertia ixx="${inertia}" iyy="${inertia}" izz="${inertia}" ixy="0" ixz="0" iyz="0"/>
        </inertial>
        <collision><geometry><sphere radius="${radius}"/></geometry></collision>
    </link>
    <joint name="${name}_x" type="prismatic">
        <parent link="rail"/><child link="${name}"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1000" velocity="5"/>
    </joint>`;
}
const robot = await parseUrdf(bytes, `<robot name="sliders"><link name="rail"/>
    ${slider("a", massA)}${slider("b", massB)}</robot>`);
const stiffness = 15000, dt = 0.00005;
const reducedMass = massA * massB / (massA + massB);
const initialA = 0.9, initialB = -0.3;
const initialMomentum = massA * initialA + massB * initialB;

console.log("damping_Ns_m,time_s,x_a_m,x_b_m,v_a_m_s,v_b_m_s,depth_m,force_b_N,momentum_kg_m_s");
for (const damping of [0, 40]) {
    const selfContact = { pairs: [["a", "b"]], stiffness, damping, friction: 0, slipSpeed: 0.01 };
    let position = new Map([["a_x", -0.08], ["b_x", 0.08]]);
    let velocity = new Map([["a_x", initialA], ["b_x", initialB]]);
    let peakDepth = 0, maxMomentumError = 0;
    for (let i = 0; i <= 2000; i++) {
        const pose = robot.forward(position);
        const load = pose.selfLoads({ velocity, selfContact });
        const xa = position.get("a_x"), xb = position.get("b_x");
        const va = velocity.get("a_x"), vb = velocity.get("b_x");
        const momentum = massA * va + massB * vb;
        maxMomentumError = Math.max(maxMomentumError, Math.abs(momentum - initialMomentum));
        const depth = Math.max(0, 2 * radius - (xb - xa));
        const force = load.effort.get("b_x");
        peakDepth = Math.max(peakDepth, depth);
        if (!(Math.abs(load.maxDepth - depth) < 1e-10 && Math.abs(force + load.effort.get("a_x")) < 1e-10
            && force >= 0 && (depth < 1e-10 || load.contacts === 1))) {
            throw new Error("Unexpected slider geometry or contact forces");
        }
        if (i % 10 === 0) console.log([damping, i * dt, xa, xb, va, vb, depth, force, momentum].join(","));
        if (i < 2000) {
            ({ position, velocity } = pose.step(dt, { velocity, gravity: [0, 0, 0], selfContact }));
        }
    }
    // The damped relative oscillator stops pushing when k*depth + c*depth'
    // first reaches zero on rebound, at phase 2*acos(zeta). The remaining
    // overlap clears at constant speed because the contact cannot pull.
    const zeta = damping / (2 * Math.sqrt(stiffness * reducedMass));
    const reference = Math.exp(-2 * zeta * Math.acos(zeta) / Math.sqrt(1 - zeta ** 2));
    const restitution = (velocity.get("b_x") - velocity.get("a_x")) / (initialA - initialB);
    console.error(JSON.stringify({ damping, peakDepth, maxMomentumError, restitution, reference }));
    if (!(peakDepth > 0 && position.get("b_x") - position.get("a_x") > 2 * radius
        && maxMomentumError < 1e-9 && Math.abs(restitution - reference) < 0.004)) {
        throw new Error("Slider momentum, separation or restitution check failed");
    }
}
