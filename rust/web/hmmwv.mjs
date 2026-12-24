// Shared HMMWV launch fixture for fixed and automatic transmission examples.
import { createShaftSystem } from "./chrono.mjs";

// chrono_models/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.cpp
export const radPerRpm = 2 * Math.PI / 60;
export const torque = [
    [-100, 300], [800, 382], [900, 490], [1000, 579], [1100, 650], [1200, 706],
    [1300, 746], [1400, 774], [1500, 789], [1600, 793], [1700, 788], [1800, 774],
    [1900, 754], [2000, 728], [2100, 697], [2200, 664], [2300, 628], [2400, 593],
    [2500, 558], [2700, -400],
];
const losses = [[-50, 30], [0, 0], [50, -30], [1000, -50], [2000, -70], [3000, -90]];
const radians = map => map.map(([rpm, value]) => [rpm * radPerRpm, value]);

// HMMWV_AutomaticTransmissionShafts.cpp. The crankshaft and impeller
// rotate together, so their inertias add.
const capacity = [[0, 15], [0.25, 15], [0.5, 15], [0.75, 16], [0.9, 18], [1, 35]];
const torqueRatio = [[0, 2], [0.25, 1.8], [0.5, 1.5], [0.75, 1.15], [1, 1]];

export async function createPowertrain(bytes, throttle, loadInertia) {
    const train = await createShaftSystem(bytes);
    const impeller = train.addShaft({ inertia: 1.1 + 0.5, speed: 100 });
    const turbine = train.addShaft({ inertia: 0.3 });
    const stator = train.addShaft({ inertia: 10.5, fixed: true });
    const drive = train.addShaft({ inertia: 0.5 + loadInertia });
    const engine = train.addEngine(impeller, stator, radians(torque), radians(losses), throttle);
    const converter = train.addTorqueConverter(impeller, turbine, stator, capacity, torqueRatio);
    return { train, impeller, turbine, stator, drive, engine, converter };
}
