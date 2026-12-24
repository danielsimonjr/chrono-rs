// Compare the SPH kernels of sph.wgsl in a browser (WebGPU, SwiftShader by default) with the f64
// Wasm functions cfdRates, shiftingVelocities, boundaryUpdate and boundarySupport, which replay the
// upstream C++ kernels.
// The first argument is the directory of the packaged runtime (with sph-gpu.mjs and sph-shader.mjs).
// Tolerance: for each output quantity, |gpu - cpu| <= 1e-5 times the largest |cpu| of that quantity in the
// scene. The scenes span 4 spacings, so the f32 rounding of the positions adds at most 3e-6 to a result.
// rust/gpu/tests/sph.rs checks the shader against the rounding of the pair terms of each marker.
const withPage = require("./webgpu-page.cjs");
const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const path = require("node:path");

const csv = name => readFileSync(path.join(__dirname, name), "utf8");
(async () => {
    const result = await withPage(process.argv[2] || "dist", async page => {
        const errors = [];
        page.on("pageerror", e => errors.push(e.message));
        const out = await page.evaluate(async ({ cfdCsv, shiftCsv, boundaryCsv }) => {
            const { createSph } = await import("./chrono.mjs");
            const { gpuSph, gpuSphBoundary } = await import("./sph-gpu.mjs");
            const adapter = await navigator.gpu.requestAdapter();
            if (!adapter) throw new Error("No WebGPU adapter");
            const device = await adapter.requestDevice();
            const sph = await createSph(await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm")));
            const rows = text => text.trim().split("\n").map(l => l.split(",").map(Number));
            const KERNEL = ["quadratic", "cubic", "quintic", "wendland"];
            const METHOD = [null, "ppst", "xsph", "ppst_xsph", "diffusion", "diffusion_xsph"];
            const neighborLists = (markers, { h, hMultiplier, minDistance, periods }) => {
                const start = [], list = [], radius = hMultiplier * h;
                markers.forEach((a, i) => {
                    start.push(list.length);
                    list.push(i);
                    markers.forEach((b, j) => {
                        if (j === i) return;
                        const { separation: d } = sph.distance(a.position, b.position, { periods, minDistance: minDistance * h });
                        if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < radius * radius) list.push(j);
                    });
                });
                start.push(list.length);
                return { start, list };
            };
            let worst = 0;
            const compare = (what, gpu, cpu) => {
                for (let k = 0; k < cpu[0].length; k++) {
                    const scale = Math.max(...cpu.map(c => (Number.isFinite(c[k]) ? Math.abs(c[k]) : 0)), Number.MIN_VALUE);
                    cpu.forEach((c, i) => {
                        if (!Number.isFinite(c[k])) {
                            if (gpu[i][k] !== c[k]) throw new Error(`${what} marker ${i} value ${k}`);
                            return;
                        }
                        const error = Math.abs(gpu[i][k] - c[k]) / scale;
                        worst = Math.max(worst, error);
                        if (error > 1e-5) throw new Error(`${what} marker ${i} value ${k}: ${gpu[i][k]} vs ${c[k]}`);
                    });
                }
            };
            const flat = r => [...r.acceleration, r.densityRate, r.positionDivergence, r.courantStep, r.accelerationStep];
            // The fluid configurations of sph-cfd.csv, without the consistent operators.
            const cases = [];
            for (const r of rows(cfdCsv)) {
                if (r[0] === 50) {
                    cases[r[1]] = {
                        parameters: {
                            kernel: KERNEL[r[2]], viscosity: r[3] ? "unilateral" : "laminar", deltaSph: r[4] === 1, h: r[7], hMultiplier: r[8],
                            markerMass: r[9], volume0: r[10], restDensity: r[11], viscosityCoefficient: r[12], soundSpeed: r[13], densityDelta: r[14],
                            minDistance: r[15], artificialViscosity: r[16], freeSurfaceThreshold: r[17], gravity: r.slice(18, 21),
                            bodyForce: r.slice(21, 24), periods: r.slice(24, 27),
                        }, markers: [],
                    };
                } else if (r[0] === 51) {
                    cases[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], code: r[12] });
                }
            }
            let rated = 0;
            for (const c of cases) {
                const neighbors = neighborLists(c.markers, c.parameters);
                const cpu = sph.cfdRates(c.parameters, c.markers, neighbors).map(flat);
                const gpu = await gpuSph(sph, c.parameters, null, c.markers, neighbors, device);
                compare("rates", (await gpu.rates()).map(flat), cpu);
                gpu.dispose();
                rated += c.markers.length;
            }
            // The shifting configurations of sph-shifting.csv, documented and compiled diffusion_xsph.
            const shifts = [];
            for (const r of rows(shiftCsv)) {
                if (r[0] === 60) {
                    shifts[r[1]] = {
                        shifting: {
                            method: METHOD[r[2]], kernel: KERNEL[r[3]], h: r[4], hMultiplier: r[5], d0: r[6], markerMass: r[7], minDistance: r[8],
                            xsphEps: r[9], ppstPush: r[10], ppstPull: r[11], diffusionA: r[12], afsm: r[13], afst: r[14], dt: r[15], periods: r.slice(19, 22),
                        },
                        fluid: {
                            kernel: KERNEL[r[3]], h: r[4], hMultiplier: r[5], markerMass: r[7], volume0: r[6] ** 3, restDensity: r[16],
                            soundSpeed: r[18], minDistance: r[8], periods: r.slice(19, 22),
                        }, markers: [],
                    };
                } else if (r[0] === 61) {
                    shifts[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], code: r[12],
                        positionDivergence: r[13] });
                }
            }
            let shifted = 0;
            for (const c of shifts) {
                const neighbors = neighborLists(c.markers, c.fluid);
                for (const compiledQuirks of [false, true]) {
                    const s = { ...c.shifting, compiledQuirks };
                    const cpu = sph.shiftingVelocities(s, c.markers, neighbors);
                    const gpu = await gpuSph(sph, c.fluid, s, c.markers, neighbors, device);
                    const rejects = divergence => gpu.shifts(divergence).then(() => false, e => e instanceof RangeError);
                    if (!await rejects()) throw new Error("shifts without a divergence on the device");
                    if (!await rejects(c.markers.map(() => NaN))) throw new Error("shifts with a NaN divergence");
                    compare(`shifting ${s.method}`, await gpu.shifts(c.markers.map(m => m.positionDivergence)), cpu);
                    gpu.dispose();
                    shifted += c.markers.length;
                }
            }
            // The boundary configurations of sph-boundary.csv: Adami and Holmes, fluid and granular, and the
            // kernel support sums.
            const walls = [];
            for (const r of rows(boundaryCsv)) {
                if (r[0] === 40) {
                    walls[r[1]] = {
                        parameters: { kernel: KERNEL[r[2]], h: r[3], hMultiplier: r[4], minDistance: r[5], gravity: r.slice(6, 9),
                            eos: ["tait", "isothermal"][r[9]], restDensity: r[10], soundSpeed: r[11], basePressure: r[12], periods: r.slice(13, 16) },
                        markers: [],
                    };
                } else if (r[0] === 41) {
                    walls[r[1]].markers.push({ position: r.slice(3, 6), velocity: r.slice(6, 9), density: r[9], pressure: r[10], viscosity: r[11],
                        code: r[12], tauDiagonal: r.slice(13, 16), tauOffDiagonal: r.slice(16, 19), acceleration: r.slice(19, 22) });
                }
            }
            const state = o => [...o.velocity, o.density, o.pressure, ...o.tauDiagonal, ...o.tauOffDiagonal];
            let bounded = 0;
            for (const c of walls) {
                const neighbors = neighborLists(c.markers, c.parameters);
                for (const method of ["adami", "holmes"]) {
                    for (const problem of ["cfd", "crm"]) {
                        const cpu = sph.boundaryUpdate(method, problem, c.parameters, c.markers, neighbors).map(state);
                        const gpu = await gpuSphBoundary(sph, method, problem, c.parameters, c.markers, neighbors, device);
                        compare(`boundary ${method} ${problem}`, (await gpu.apply()).map(state), cpu);
                        if (method === "holmes") compare("support", await gpu.support(), sph.boundarySupport(c.parameters, c.markers, neighbors));
                        gpu.dispose();
                        bounded += c.markers.length;
                    }
                }
            }
            // The consistent operators are rejected.
            const c = cases[0];
            const rejected = await gpuSph(sph, { ...c.parameters, consistentGradient: true }, null, c.markers,
                neighborLists(c.markers, c.parameters), device).then(() => false, () => true);
            return { worst, rated, shifted, bounded, rejected, adapter: adapter.info?.description ?? "" };
        }, { cfdCsv: csv("sph-cfd.csv"), shiftCsv: csv("sph-shifting.csv"), boundaryCsv: csv("sph-boundary.csv") });
        assert.deepEqual(errors, []);
        return out;
    });
    assert.ok(result.rejected, "the consistent operators must be rejected");
    assert.ok(result.bounded > 0);
    console.log(`sph WebGPU: ${result.rated} rates, ${result.shifted} shifts and ${result.bounded} boundary states, largest error ${result.worst} of the largest value`);
})().catch(error => {
    console.error(error);
    process.exitCode = 1;
});
