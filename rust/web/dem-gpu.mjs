// WebGPU backend for equal-radius, equal-mass frictionless particles.
// Keep the last committed state on the host for rollback and device loss.
import { shader } from "./dem-shader.mjs";

export async function gpuSolver(options, initial, providedDevice) {
    const { radius, mass, stiffness, damping, gravity, min, max } = options;
    const params = new Float32Array([radius, mass, stiffness, damping, ...gravity, 0, ...min, 0, ...max, 0]);
    const count = initial.length / 6;
    const committed = new Float32Array(count * 8);
    for (let i = 0; i < count; i++) {
        committed.set(initial.subarray(i * 6, i * 6 + 3), i * 8);
        committed.set(initial.subarray(i * 6 + 3, i * 6 + 6), i * 8 + 4);
    }
    if (!committed.every(Number.isFinite) || !params.every(Number.isFinite)
        || params[0] <= 0 || params[1] <= 0 || params[2] <= 0
        || [0, 1, 2].some(i => params[12+i] - params[8+i] < 2 * params[0])) {
        throw new RangeError("DEM inputs exceed float32 limits");
    }
    const device = providedDevice ?? await (await globalThis.navigator?.gpu?.requestAdapter())?.requestDevice();
    if (!device) throw new Error("WebGPU unavailable. Use the wasm backend or provide a GPUDevice.");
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
        const size = committed.byteLength;
        const groups = Math.ceil(count / 64);
        if (size > device.limits.maxStorageBufferBindingSize || groups > device.limits.maxComputeWorkgroupsPerDimension) {
            throw new RangeError("Particle count exceeds device limits");
        }
        const pipeline = await device.createComputePipelineAsync({
            layout: "auto", compute: { module: device.createShaderModule({ code: shader }), entryPoint: "main" },
        });
        const usage = GPUBufferUsage;
        const states = [0, 1].map(() => allocate(size, usage.STORAGE | usage.COPY_DST | usage.COPY_SRC));
        const uniform = allocate(64, usage.UNIFORM | usage.COPY_DST);
        const readback = allocate(size, usage.MAP_READ | usage.COPY_DST);
        const bindings = states.map((state, i) => device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: [state, states[1-i], uniform].map((buffer, binding) => ({ binding, resource: { buffer } })),
        }));
        async function run(dt, steps) {
            params[7] = dt;
            if (!Number.isFinite(params[7]) || params[7] <= 0) throw new RangeError("Invalid float32 step");
            device.queue.writeBuffer(uniform, 0, params);
            device.queue.writeBuffer(states[0], 0, committed);
            const encoder = device.createCommandEncoder();
            const pass = encoder.beginComputePass();
            pass.setPipeline(pipeline);
            for (let i = 0; i < steps; i++) {
                pass.setBindGroup(0, bindings[i % 2]);
                pass.dispatchWorkgroups(groups);
            }
            pass.end();
            encoder.copyBufferToBuffer(states[steps % 2], 0, readback, 0, size);
            device.queue.submit([encoder.finish()]);
            await readback.mapAsync(GPUMapMode.READ);
            try {
                const result = new Float32Array(readback.getMappedRange());
                const data = new Float64Array(initial.length);
                for (let i = 0; i < count; i++) {
                    const k = 8 * i;
                    if (result[k+3] !== 0) throw new RangeError("Invalid DEM particle state");
                    data.set(result.subarray(k, k+3), i * 6);
                    data.set(result.subarray(k+4, k+7), i * 6 + 3);
                }
                if (!data.every(Number.isFinite)) throw new RangeError("Nonfinite DEM result");
                committed.set(result);
                return data;
            } finally {
                readback.unmap();
            }
        }
        return { run, dispose };
    } catch (error) {
        dispose();
        throw error;
    }
}
