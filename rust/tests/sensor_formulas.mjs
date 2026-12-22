// Usage: node rust/tests/sensor_formulas.mjs [path/to/chrono_rs.wasm]
// Both branches of the filters in the Wasm module, against sensor-formulas.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createImageFilters, createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const image = await createImageFilters(source);
const text = await readFile(new URL("./sensor-formulas.csv", import.meta.url), "utf8");
const names = ["cuda", "cpu"];
let input, seed, compared = 0;
for (const [kind, ...row] of text.trim().split("\n").map(line => line.split(",").map(Number))) {
    if (kind === 4) {
        seed = row[0];
        input = Uint8Array.from(row.slice(1));
    } else if (kind === 5) {
        const [formulas, model, a, b, ...expected] = row;
        const filter = model === 0 ? image.gaussianNoise : image.pixelNoise;
        const options = { formulas: names[formulas] };
        assert.deepEqual([...filter(input, a, b, seed, options)], expected);
        if (formulas === 0) assert.deepEqual([...filter(input, a, b, seed)], expected);
        compared++;
    } else if (kind === 6) {
        assert.deepEqual([...image.grayscale(input, { formulas: names[row[0]] })], row.slice(1));
        if (row[0] === 0) assert.deepEqual([...image.grayscale(input)], row.slice(1));
        compared++;
    }
}
assert.equal(compared, 8);
assert.throws(() => image.grayscale(input, { formulas: "metal" }), RangeError);

// A sphere of 1 m at 5 m, and beams that miss it.
const world = await createSystem(source);
world.addBody({ fixed: true, position: [5, 0, 0], radius: 1 });
const scan = (mode, formulas) => world.scan({
    width: 9, height: 1, fov: Math.PI, near: 0.1, far: 50,
    beam: { sampleRadius: 2, mode, ...(formulas ? { formulas } : {}) },
});
const ranges = frame => Array.from({ length: frame.data.length / 6 }, (_, i) => frame.data[6 * i]);
for (const mode of ["mean", "first", "last", "strongest", "dual"]) {
    const cpu = ranges(scan(mode)), cuda = ranges(scan(mode, "cuda"));
    assert.deepEqual(ranges(scan(mode, "cpu")), cpu);
    assert.ok(cpu.some(r => r === 0) && cpu.some(r => r > 3 && r < 6));
    const far = i => mode === "first" || (mode === "dual" && i % 2 === 1);
    // CUDA has no kernel for the last return.
    const base = mode === "last" ? ranges(scan("mean")) : cpu;
    assert.deepEqual(cuda, base.map((r, i) => r === 0 && far(i) ? 1e10 : r));
}
assert.throws(() => scan("mean", "metal"), RangeError);

// CUDA lets a negative range mirror a point, the CPU code limits the range.
const cloud = formulas => scan("mean").pointCloud({ noise: { range: 30 }, seed: 5, ...(formulas ? { formulas } : {}) });
assert.deepEqual(cloud().data, cloud("cpu").data);
const behind = frame => Array.from({ length: frame.count }, (_, i) => frame.point(i).position[0]).filter(x => x < 0).length;
assert.equal(behind(cloud("cpu")), 0);
let mirrored = 0;
for (let seed = 1; seed < 9; seed++) {
    mirrored += behind(scan("mean").pointCloud({ noise: { range: 30 }, seed, formulas: "cuda" }));
}
assert.ok(mirrored > 0);
assert.throws(() => cloud("metal"), RangeError);
console.log(`sensor formulas: ${compared} images, 5 return modes`);
