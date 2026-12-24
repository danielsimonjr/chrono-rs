// Render the same scene in color, depth, normals and noisy grayscale.
// node color-camera.mjs > camera.ppm
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters, createSystem } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const world = await createSystem(source);
const filters = await createImageFilters(source);
world.addBody({ fixed: true, position: [6, 0, -0.1], box: [16, 16, 0.2] });
world.addBody({ position: [4.6, 1.45, 0.72], radius: 0.72 });
const block = world.addBody({ position: [5.4, 0.1, 0.93], box: [1.2, 1.2, 1.86] });
world.setOrientation(block, [Math.cos(0.24), 0, 0, Math.sin(0.24)]);
world.addBody({ position: [4.45, -1.35, 0.67], cylinder: [0.62, 1.34] });
const bar = world.addBody({ position: [3.25, 0.18, 0.18], capsule: [0.18, 1.16] });
world.setOrientation(bar, [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);

const width = 400, height = 240;
const pose = { width, height, fov: 1.08, maxDepth: 14, position: [0, 0, 2.15],
    rotation: [Math.cos(0.155), 0, Math.sin(0.155), 0] };
const colors = [[208, 219, 227], [255, 110, 64], [54, 123, 209], [38, 190, 159], [255, 193, 52]];
const rgba = world.colorCamera({ ...pose, colors, direction: [-1, 1, 2], ambient: 0.3, background: [23, 36, 60] });
const depth = filters.depthRgba(world.depthCamera(pose).data, [2, 8]);
const normals = filters.normalRgba(world.normalCamera(pose).data);
const gray = filters.grayscale(filters.pixelNoise(rgba, 0.003, 0.0001, 177));
assert.deepEqual(filters.tensorRgba(filters.rgbaTensor(rgba, "chw"), "chw"), rgba);
assert.equal(rgba[3], 255);

// A PPM file starts at the upper left, the sensor at the lower left.
const pixels = Buffer.alloc(3 * 4 * width * height);
for (let row = 0; row < height; row++) {
    for (let column = 0; column < width; column++) {
        const i = row * width + column;
        const top = 3 * ((height - 1 - row) * 2 * width + column);
        const bottom = top + 6 * width * height;
        for (let c = 0; c < 3; c++) {
            pixels[top + c] = rgba[4 * i + c];
            pixels[top + 3 * width + c] = depth[4 * i + c];
            pixels[bottom + c] = normals[4 * i + c];
            pixels[bottom + 3 * width + c] = gray[i];
        }
    }
}
process.stdout.write(`P6\n${2*width} ${2*height}\n255\n`);
process.stdout.write(pixels);
