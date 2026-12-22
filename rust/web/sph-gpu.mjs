// WebGPU driver of the SPH fluid rates and particle shifting. The Wasm module packs the state for
// sph-shader.mjs, checks the f32 range and the readback, as described in rust/src/sph/device.rs.
// rust/gpu/src/sph.rs records the same commands.
import { shader } from "./sph-shader.mjs";

// host is the object of createSph. parameters and markers follow cfdRates; shiftingParameters
// follow shiftingVelocities (with d0 and dt) and may be omitted. neighbors is { start, list }.
export async function gpuSph(host, parameters, shiftingParameters, markers, neighbors, providedDevice) {
    const setup = host.gpuPack(parameters, shiftingParameters, markers, neighbors);
    const device = providedDevice ?? await (await globalThis.navigator?.gpu?.requestAdapter())?.requestDevice();
    if (!device) throw new Error("WebGPU unavailable. Use the wasm functions or provide a GPUDevice.");
    const buffers = [];
    function dispose() {
        for (const buffer of buffers) buffer.destroy();
        if (!providedDevice) device.destroy();
    }
    function allocate(size, usage) {
        const buffer = device.createBuffer({ size, usage });
        buffers.push(buffer);
        return buffer;
    }
    try {
        const { limits, queue } = device;
        const n = setup.count, groups = Math.ceil(n / 64);
        if (4 * Math.max(setup.neighbors.length, 8 * n) > limits.maxStorageBufferBindingSize
            || groups > limits.maxComputeWorkgroupsPerDimension) {
            throw new RangeError("SPH marker or neighbor count exceeds device limits");
        }
        const module = device.createShaderModule({ code: shader });
        const build = entryPoint => device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint } });
        const bind = (pipeline, entries) => device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: entries.map(([binding, buffer]) => ({ binding, resource: { buffer } })),
        });
        const usage = GPUBufferUsage, output = usage.STORAGE | usage.COPY_DST | usage.COPY_SRC;
        const upload = data => {
            const buffer = allocate(data.byteLength, usage.STORAGE | usage.COPY_DST);
            queue.writeBuffer(buffer, 0, data);
            return buffer;
        };
        const uniform = allocate(setup.parameters.byteLength, usage.UNIFORM | usage.COPY_DST);
        queue.writeBuffer(uniform, 0, setup.parameters);
        const inputs = [setup.position, setup.velocity, setup.rhoPresMu, setup.neighbors].map(upload);
        const rates = allocate(32 * n, output), shifts = allocate(16 * n, output);
        const readback = allocate(32 * n, usage.MAP_READ | usage.COPY_DST);
        const entries = [[0, uniform], ...inputs.map((b, i) => [i + 1, b]), [5, rates]];
        const ratesPipeline = await build("cfdRates");
        const ratesBindings = bind(ratesPipeline, entries);
        const shiftPipeline = shiftingParameters ? await build("shifting") : null;
        const shiftBindings = shiftPipeline && bind(shiftPipeline, [...entries, [6, shifts]]);
        async function run(pipeline, bindings, source, floats) {
            const encoder = device.createCommandEncoder();
            const pass = encoder.beginComputePass();
            pass.setPipeline(pipeline);
            pass.setBindGroup(0, bindings);
            pass.dispatchWorkgroups(groups);
            pass.end();
            encoder.copyBufferToBuffer(source, 0, readback, 0, 4 * floats);
            queue.submit([encoder.finish()]);
            await readback.mapAsync(GPUMapMode.READ, 0, 4 * floats);
            try {
                return new Float32Array(readback.getMappedRange(0, 4 * floats)).slice();
            } finally {
                readback.unmap();
            }
        }
        let held = false; // whether the rates buffer holds a position divergence
        // CfdCalcRHS_D for every marker, in the form of cfdRates.
        async function computeRates() {
            const readback = await run(ratesPipeline, ratesBindings, rates, 8 * n);
            held = true;
            return host.gpuRates(readback, n);
        }
        // Calc_Shifting_D with the given divergence of each marker, or with the divergence that the
        // device holds from the last call of either function.
        async function computeShifts(divergence) {
            if (!shiftPipeline) throw new RangeError("No shifting parameters");
            if (divergence) {
                const aux = new Float32Array(4 * n);
                divergence.forEach((d, i) => { aux[4 * i + 1] = d; });
                if (divergence.length !== n || !aux.every(Number.isFinite)) throw new RangeError("One finite divergence per marker");
                queue.writeBuffer(rates, 16 * n, aux);
                held = true;
            }
            if (!held) throw new RangeError("No divergence on the device: call rates first");
            return host.gpuShifts(await run(shiftPipeline, shiftBindings, shifts, 4 * n), n);
        }
        return { rates: computeRates, shifts: computeShifts, dispose };
    } catch (error) {
        dispose();
        throw error;
    }
}

// WebGPU driver of the boundary kernels (calcKernelSupport_D and the Adami or Holmes extrapolation,
// rust/gpu/src/sph.rs SphBoundary). host is the object of createSph; the other arguments follow
// boundaryUpdate. apply() returns the states of boundaryUpdate, support() those of boundarySupport.
export async function gpuSphBoundary(host, method, problem, parameters, markers, neighbors, providedDevice) {
    const setup = host.gpuBoundaryPack(method, problem, parameters, markers, neighbors);
    const device = providedDevice ?? await (await globalThis.navigator?.gpu?.requestAdapter())?.requestDevice();
    if (!device) throw new Error("WebGPU unavailable. Use the wasm functions or provide a GPUDevice.");
    const buffers = [];
    function dispose() {
        for (const buffer of buffers) buffer.destroy();
        if (!providedDevice) device.destroy();
    }
    function allocate(size, usage) {
        const buffer = device.createBuffer({ size, usage });
        buffers.push(buffer);
        return buffer;
    }
    try {
        const { limits, queue } = device;
        const n = setup.count, groups = Math.ceil(n / 64);
        if (4 * Math.max(setup.neighbors.length, 16 * n) > limits.maxStorageBufferBindingSize
            || groups > limits.maxComputeWorkgroupsPerDimension) {
            throw new RangeError("SPH marker or neighbor count exceeds device limits");
        }
        const module = device.createShaderModule({ code: shader });
        const build = entryPoint => device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint } });
        const bind = (pipeline, entries) => device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: entries.map(([binding, buffer]) => ({ binding, resource: { buffer } })),
        });
        const usage = GPUBufferUsage, output = usage.STORAGE | usage.COPY_DST | usage.COPY_SRC;
        const upload = data => {
            const buffer = allocate(data.byteLength, usage.STORAGE | usage.COPY_DST);
            queue.writeBuffer(buffer, 0, data);
            return buffer;
        };
        const uniform = allocate(setup.parameters.byteLength, usage.UNIFORM | usage.COPY_DST);
        queue.writeBuffer(uniform, 0, setup.parameters);
        const [position, velocity, rhoPresMu, extra, lists] =
            [setup.position, setup.velocity, setup.rhoPresMu, setup.boundary, setup.neighbors].map(upload);
        const support = allocate(16 * n, output), state = allocate(64 * n, output);
        const readback = allocate(64 * n, usage.MAP_READ | usage.COPY_DST);
        const supportPipeline = await build("kernelSupport");
        const supportBindings = bind(supportPipeline, [[0, uniform], [1, position], [3, rhoPresMu], [4, lists], [8, support]]);
        const boundaryPipeline = await build("boundary");
        const boundaryBindings = bind(boundaryPipeline, [[0, uniform], [1, position], [2, velocity], [3, rhoPresMu], [4, lists],
            [7, extra], [8, support], [9, state]]);
        async function run(passes, source, floats) {
            const encoder = device.createCommandEncoder();
            for (const [pipeline, bindings] of passes) {
                const pass = encoder.beginComputePass();
                pass.setPipeline(pipeline);
                pass.setBindGroup(0, bindings);
                pass.dispatchWorkgroups(groups);
                pass.end();
            }
            encoder.copyBufferToBuffer(source, 0, readback, 0, 4 * floats);
            queue.submit([encoder.finish()]);
            await readback.mapAsync(GPUMapMode.READ, 0, 4 * floats);
            try {
                return new Float32Array(readback.getMappedRange(0, 4 * floats)).slice();
            } finally {
                readback.unmap();
            }
        }
        const supportPass = [supportPipeline, supportBindings], boundaryPass = [boundaryPipeline, boundaryBindings];
        return {
            async apply() {
                const passes = method === "holmes" ? [supportPass, boundaryPass] : [boundaryPass];
                return host.gpuBoundary(await run(passes, state, 16 * n), n);
            },
            async support() {
                return host.gpuSupport(await run([supportPass], support, 4 * n), n);
            },
            dispose,
        };
    } catch (error) {
        dispose();
        throw error;
    }
}
