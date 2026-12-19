// Compare vertical response at a fixed 1 kHz sample rate. The road is a
// triangulated 30 mm bump under only the left wheels, starting at X = 7 m.
import { createVehicle, createSeatLogger } from "./chrono.mjs";
import { readFile } from "node:fs/promises";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const car = await createVehicle(source, { speed: 8 });
const dt = 0.001;
const logger = await createSeatLogger(source, dt);
car.addHeightfield([8, 1, 0], 2, 1, 0.8, 5, [0, 0.015, 0.03, 0.015, 0, 0, 0.015, 0.03, 0.015, 0]);
car.enableSuspension();
console.log("time_s,x_m,heave_m,pitch_rad,roll_rad,left_front_N,right_front_N,az_m_s2,weighted_az_m_s2");
for (let i = 0; i < 3000; i++) {
    car.step(dt, {});
    const { speed, acceleration, time, position } = car.state();
    const { heave, pitch, roll, normalLoads } = car.suspension();
    const weighted = logger.add(speed, acceleration);
    console.log([time, position[0], heave, pitch, roll, ...normalLoads.slice(0, 2), acceleration[2], weighted[2]]
        .map(x => x.toFixed(8)).join(","));
}
console.error(JSON.stringify(logger.metrics()));
