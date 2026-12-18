// A right-angle gearbox with no mounting reaction. A spherical inertia lets
// the housing spin freely about the constant direction of its local torque.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const system = await createShaftCoupledSystem(bytes);
const { world, train } = system;
const ia = 1, ib = 2, ih = 3, drive = 14, ratio = 0.5;
const a = train.addShaft({ inertia: ia, torque: drive });
const b = train.addShaft({ inertia: ib });
const housing = world.addBody({ mass: 12 });
world.setInertia(housing, [ih, ih, ih]);
// Rotate local X onto world Y so a frame mix-up would change the result.
world.setOrientation(housing, [Math.SQRT1_2, 0, 0, Math.SQRT1_2]);
const gearbox = system.addGearbox(a, b, housing, ratio, [1, 0, 0], [0, 0, 1]);
if (process.argv[3]) await writeFile(process.argv[3], system.checkpoint(), { flag: "wx" });

// Differentiate r * speedA - speedB + r * omegaX - omegaZ = 0 and
// substitute each acceleration from the applied and reaction torques.
const inverse = ratio ** 2 / ia + 1 / ib + (ratio ** 2 + 1) / ih;
const lambda = -(ratio * drive / ia) / inverse;
const dt = 0.002;
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-8, `expected ${expected}, got ${actual}`);
}

console.log("time_s,input_rad_s,output_rad_s,local_x_rad_s,local_y_rad_s,local_z_rad_s,input_Nm,output_Nm,local_x_Nm,local_y_Nm,local_z_Nm,reaction_power_W");
for (let i = 1; i <= 1000; i++) {
    system.step(dt);
    const t = i * dt;
    const u = train.state(a).speed, v = train.state(b).speed;
    const w = world.directionToLocal(housing, world.state(housing).angularVelocity);
    const force = system.gearboxReactions(gearbox);
    near(force.input, ratio * lambda);
    near(force.output, -lambda);
    near(force.housing[0], ratio * lambda);
    near(force.housing[1], 0);
    near(force.housing[2], -lambda);
    near(u, t * (drive + ratio * lambda) / ia);
    near(v, -t * lambda / ib);
    near(w[0], t * ratio * lambda / ih);
    near(w[1], 0);
    near(w[2], -t * lambda / ih);
    near(ratio * u - v + ratio * w[0] - w[2], 0);
    const power = u * force.input + v * force.output
        + w.reduce((sum, speed, j) => sum + speed * force.housing[j], 0);
    near(power, 0);
    if (i % 5 === 0) {
        console.log([t, u, v, ...w, force.input, force.output, ...force.housing, power]
            .map(value => value.toFixed(10)).join(","));
    }
}
