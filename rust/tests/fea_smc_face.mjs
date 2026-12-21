// A one-kilogram point rides above the interior of the moving upper triangle.
import { replay, scene, upper } from "./common/smc_linked.mjs";

const file = new URL("fea-smc-face.csv", import.meta.url);
const normal = [-9, -9, 16].map(x => x / Math.sqrt(418));
const offset = 1 / 16;
const point = [1 / 16, 1 / 16, 23 / 128].map((x, i) => x + offset * normal[i]);
const test = await scene(point);
const link = { node: 6, face: upper, area: [0.25, 0.25], offset };

// The fixture reports physical force on node 6, including after separation.
// Reversing winding and offset together must preserve that force.
await replay(test, file, 9, [], [link], 1);
await replay(test, file, 9, [], [{ ...link, face: [0, 2, 1], offset: -offset }], 1);
