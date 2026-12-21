// Reduced HMMWV shared by the open-loop and closed-loop steering comparisons.
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../../web/chrono.mjs";

export const read = file => readFile(new URL("../../../data/vehicle/hmmwv/" + file, import.meta.url), "utf8");
const [body, steering, front, rear, rim, fiala] = await Promise.all([
    read("chassis/HMMWV_Chassis.json"),
    read("steering/HMMWV_RackPinion.json"),
    read("suspension/HMMWV_DoubleWishboneReducedFront.json"),
    read("suspension/HMMWV_DoubleWishboneReducedRear.json"),
    read("wheel/HMMWV_Wheel.json"),
    read("tire/HMMWV_FialaTire.json"),
]);
export { rim, fiala };

export async function vehicleBench(module, road, stop = false) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world, train } = system;
    world.setJointSolver("bb");
    const { body: base, reference } = world.addChassis(body, { speed: 3 });
    const mount = (x, z = 0) => reference.position.map((v, i) => v + [x, 0, z][i]);
    const rack = world.addSteering(base, steering, mount(1.688965 - 0.25, 0.054));
    const corners = [];
    const spin = road ? 6.8 : 0;
    const tire = stop ? await read("tire/HMMWV_TMeasyTire.json") : road ? fiala : undefined;
    if (road) {
        world.resetWheelTerrain(-0.466, 0.5);
        world.addWheelPatch([0, 5, -0.466], 200, 10, 0.75);
    }
    for (const [source, x, link] of [[front, 1.688965, rack.link], [rear, -1.688965, undefined]]) {
        const axle = system.addReducedAxle(base, source, mount(x), [spin, spin], link, stop);
        axle.spindles.forEach((spindle, i) => {
            corners.push({ wheel: world.addWheel(spindle, rim, tire), spindle, shock: axle.shocks[i],
                tie: axle.rods[i][4], hub: axle.hubs[i], shaft: axle.shafts[i], coupling: axle.couplings[i] });
        });
    }
    return { system, world, train, rack, base, corners };
}
