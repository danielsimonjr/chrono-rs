// Run with Node from the extracted package. Optional arguments point to
// the built module and a Chrono path when running from the source tree.
import { readFile } from "node:fs/promises";
import { createVehicle } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const path = await readFile(process.argv[3] ?? new URL("ISO_double_lane_change.txt", import.meta.url), "utf8");
const car = await createVehicle(bytes, { position: [-50, -125, 0.1], speed: 6 });
car.follow(path, { targetSpeed: 6 });
console.log("time_s,x_m,y_m,yaw_rad,speed_m_s,steering,throttle,brake");
for (let i = 1; i <= 1800; i++) {
    car.step(0.01);
    if (i % 10 !== 0) continue;
    const { time, position: [x, y], yaw, speed, inputs } = car.state();
    const row = [time, x, y, yaw, speed, inputs.steering, inputs.throttle, inputs.brake];
    console.log(row.map(value => value.toFixed(6)).join(","));
}
