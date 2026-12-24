import assert from "node:assert/strict";
import { createSystem } from "../../web/chrono.mjs";

export const dt = 1 / 32768;

export async function setup(module, throttle) {
    const world = await createSystem(module, [0, 0, -2]);
    const a = world.addBody({ mass: 500 });
    const b = world.addBody({ mass: 400, position: [.5, .25, 0] });
    for (const id of [a, b]) world.setInertia(id, [12, 15, 20]);
    world.setVelocity(a, [-.01, .0625, .125]);
    world.setVelocity(b, [.01, -.0625, -.125]);
    world.setAngularVelocity(a, [-.125, .0625, .03125]);
    world.setAngularVelocity(b, [.125, -.03125, -.0625]);
    const id = world.addHydraulic(a, b, {
        anchorA: [.125, .25, .0625], anchorB: [-.125, 0, .0625], throttle,
    });
    assert.equal(id, 0);
    return world;
}

export function measure(world) {
    const { spool, pressure, stroke, speed, force } = world.hydraulicState(0);
    const values = [spool, ...pressure, stroke, speed, force];
    for (const id of [0, 1]) {
        const b = world.state(id), applied = world.appliedLoad(id);
        values.push(...b.position, ...b.orientation, ...b.velocity, ...b.angularVelocity,
            ...applied.force, ...applied.torque);
    }
    return values;
}
