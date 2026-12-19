// Repeat the full HMMWV turn using external part files in the standalone package.
// Usage: node hmmwv-json.mjs [chrono_rs.wasm] [new-checkpoint.bin] > run.csv
import { readFile } from "node:fs/promises";
import { runTurn } from "./hmmwv-turn.mjs";

const read = name => readFile(new URL(name, import.meta.url), "utf8");
// Choose the local files explicitly. The manifest only addresses catalog keys.
const names = [
    "chassis/HMMWV_Chassis",
    "steering/HMMWV_PitmanArm",
    "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];
const parts = Object.fromEntries(await Promise.all(names.map(async name =>
    [`hmmwv/${name}.json`, await read(name.split("/")[1] + ".json")])));
const manifest = await read("HMMWV_Vehicle_4WD.json");
const tire = await read("HMMWV_FialaTire.json");
const engine = await read("HMMWV_EngineShafts.json");
const transmission = await read("HMMWV_AutomaticTransmissionShafts.json");

await runTurn((system, speed) => {
    const car = system.addWheeledVehicle(manifest, parts, {
        position: [0, 0, 0.466], speed, spin: Array(4).fill(speed / 0.44), tire,
    });
    const power = system.addShaftPowertrain(car.chassis.body, car.line.drive, engine, transmission);
    return { ...car, chassis: car.chassis.body, pitman: car.steering, power };
});
