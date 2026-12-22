// Run from the repository root after building the Wasm module. Replays
// sph-kernels.csv through the Wasm exports with the tolerance of the native
// replay: |value - reference| <= 1e-12 max(1, |reference|). Integer results are exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSph } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const sph = await createSph(module);
const csv = await readFile(new URL("sph-kernels.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const KERNELS = ["quadratic", "cubic", "quintic", "wendland"];
const EOS = ["tait", "isothermal"];
const close = (a, b, what) => assert.ok(Math.abs(a - b) <= 1e-12 * Math.max(1, Math.abs(b)), `${what}: ${a} vs ${b}`);
const all = (a, b, what) => a.forEach((x, i) => close(x, b[i], what));
const seen = new Set();

for (const [tag, ...v] of rows) {
    seen.add(tag);
    const what = `tag ${tag}: ${v}`;
    switch (tag) {
    case 1: close(sph.kernelValue(KERNELS[v[0]], v[2], v[1]), v[3], what); break;
    case 2: all(sph.kernelGradient(KERNELS[v[0]], v.slice(2, 5), v[1]), v.slice(5, 8), what); break;
    case 3: close(sph.pressure(EOS[v[0]], v[4], { restDensity: v[1], soundSpeed: v[2], basePressure: v[3] }), v[5], what); break;
    case 4: close(sph.density(EOS[v[0]], v[4], { restDensity: v[1], soundSpeed: v[2], basePressure: v[3] }), v[5], what); break;
    case 5: close(sph.ferrariSpeed(v[2], v[0], v[1]), v[3], what); break;
    case 6: assert.equal(sph.minimumImageShift(v[0], v[1]), v[2], what); break;
    case 7: {
        const { separation, moved } = sph.distance(v.slice(0, 3), v.slice(3, 6), { periods: v.slice(6, 9), minDistance: v[9] * v[10] });
        all([...separation, ...moved], v.slice(11, 17), what);
        break;
    }
    case 8: assert.deepEqual(sph.gridPosition(v.slice(4, 7), { origin: v.slice(0, 3), cellSize: v[3] }), v.slice(7, 10), what); break;
    case 9: {
        const periodic = [1, 2, 4].map(bit => (v[3] & bit) !== 0);
        assert.equal(sph.gridHash(v.slice(4, 7), { size: v.slice(0, 3), periodic }), v[7], what);
        break;
    }
    case 10: {
        const id = sph.gridCellId(v.slice(3, 6), { size: v.slice(0, 3) });
        assert.equal(id ?? v[0] * v[1] * v[2], v[6], what);
        break;
    }
    case 11: assert.equal(sph.reduceIndex(v[0], v[1], v[2] !== 0), v[3], what); break;
    case 12: assert.equal(sph.cellPosition(v[0], v[1]), v[2], what); break;
    case 13: assert.equal(sph.centerCellId(v.slice(0, 8), v[8]), v[9], what); break;
    case 14: all(sph.rotationMatrix(v.slice(0, 4)).flat(), v.slice(4, 13), what); break;
    case 15: all(sph.inverseRotate(v.slice(0, 4), v.slice(4, 7)), v.slice(7, 10), what); break;
    default: assert.fail(what);
    }
}
assert.equal(seen.size, 15);
assert.equal(rows.length, 1593);

for (const call of [
    () => sph.kernelValue("gauss", 0.1, 1), () => sph.kernelValue("cubic", 0.1, 0), () => sph.kernelValue("cubic", NaN, 1),
    () => sph.kernelGradient("cubic", [1, 0], 1), () => sph.pressure("ideal", 1, { restDensity: 1, soundSpeed: 1 }),
    () => sph.pressure("tait", 1, { restDensity: 0, soundSpeed: 1 }), () => sph.ferrariSpeed(1, 0, 1),
    () => sph.gridHash([0, 0, 0], { size: [2, 2, 0] }), () => sph.gridHash([0.5, 0, 0], { size: [2, 2, 2] }),
    () => sph.gridHash([0, 0, 0], { size: [2, 2, 2], periodic: [1, 0, 0] }),
    () => sph.gridPosition([1e30, 0, 0], { origin: [0, 0, 0], cellSize: 1 }),
    () => sph.centerCellId([1, 2, 3, 4, 5, 6, 7], 0), () => sph.rotationMatrix([1, 0, 0]),
    () => sph.distance([0, 0, 0], [1, 0, 0], { minDistance: NaN }),
]) {
    assert.throws(call, RangeError);
}
assert.equal(sph.gridCellId([2, 0, 0], { size: [2, 2, 2] }), null);
