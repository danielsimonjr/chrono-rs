// WebGPU backend for equal-radius, equal-mass particles.
// Keep committed particles on the host and optional contact history on the GPU.
import { shader } from "./dem-shader.mjs";

export async function gpuSolver(options, initial, providedDevice) {
    const { radius, mass, stiffness, damping, gravity, min, max } = options;
    const material = options.materialParameters;
    if (material != null && (material.length !== 6 || !Array.from(material).every((v, i) =>
        Number.isFinite(v) && (i % 3 === 2 ? v <= 0 : Math.fround(v) > 0)))) {
        throw new RangeError("Invalid DEM material parameters");
    }
    const { coefficient = 0, stiffness: kt = 0, damping: gamma = 0, mode = "single" } = options.friction ?? {};
    if (!["single", "multi"].includes(mode)
        || (material && coefficient > 0 && mode !== "multi")
        || (!material && mode === "multi" && !(Math.fround(kt) > 0))) {
        throw new RangeError("Invalid DEM friction mode or tangential stiffness");
    }
    const multi = mode === "multi" && Math.fround(coefficient) > 0;
    const { pair = 0, wall = 0 } = options.rollingResistance ?? {};
    if (![pair, wall].every(x => Number.isFinite(x) && x >= 0)) {
        throw new RangeError("Invalid DEM rolling resistance");
    }
    const { cohesionRatio = 0, adhesionRatio = 0 } = options;
    if (![cohesionRatio, adhesionRatio].every(x => Number.isFinite(x) && x >= 0 && Number.isFinite(Math.fround(x)))) {
        throw new RangeError("Invalid DEM cohesion or adhesion ratio");
    }
    // Each overlap attracts with a fraction of one full particle's weight.
    // Compute once on the host to avoid overflow when squaring gravity in f32.
    const weight = mass * Math.hypot(...gravity);
    const cohesion = cohesionRatio === 0 ? 0 : cohesionRatio * weight;
    const adhesion = adhesionRatio === 0 ? 0 : adhesionRatio * weight;
    const [pairE, pairG, pairBeta, wallE, wallG, wallBeta] = material ?? [0, 0, 0, 0, 0, 0];
    const params = new Float32Array([radius, mass, stiffness, damping, ...gravity, 0, ...min, pair, ...max, wall,
        coefficient, kt, gamma, Number(multi),
        pairE, pairG, pairBeta, radius / 2, wallE, wallG, wallBeta, radius,
        cohesion, adhesion, 0, 0]); // Pad the final uniform block to 16 bytes.
    const count = initial.length / 6;
    // Each particle owns one row of ordered pair displacements plus six walls.
    // Bound both GPU copies together to 64 MiB. Single-step uses a dummy vec4.
    const historyBytes = multi ? 16 * count * (count + 6) : 16;
    if (historyBytes > 32 * 1024 * 1024) {
        throw new RangeError("WebGPU multi-step DEM history exceeds 64 MiB");
    }
    const { spins } = options;
    if ((spins !== undefined && spins.length !== 3 * count) || params.subarray(16, 19).some(x => x < 0)) {
        throw new RangeError("Invalid DEM spin or friction");
    }
    // Each storage record contains three aligned vec4s. Public snapshots
    // remain tightly packed XYZ positions and velocities.
    const committed = new Float32Array(count * 12);
    for (let i = 0; i < count; i++) {
        committed.set(initial.subarray(i * 6, i * 6 + 3), i * 12);
        committed.set(initial.subarray(i * 6 + 3, i * 6 + 6), i * 12 + 4);
        if (spins) committed.set(spins.subarray(i * 3, i * 3 + 3), i * 12 + 8);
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
        const maxSize = Math.min(device.limits.maxStorageBufferBindingSize, device.limits.maxBufferSize);
        if (Math.max(size, historyBytes) > maxSize || groups > device.limits.maxComputeWorkgroupsPerDimension) {
            throw new RangeError("Particle count exceeds device limits");
        }
        const pipeline = await device.createComputePipelineAsync({
            layout: "auto", compute: { module: device.createShaderModule({ code: shader }), entryPoint: "main" },
        });
        const usage = GPUBufferUsage;
        const states = [0, 1].map(() => allocate(size, usage.STORAGE | usage.COPY_DST | usage.COPY_SRC));
        const uniform = allocate(params.byteLength, usage.UNIFORM | usage.COPY_DST);
        const readback = allocate(size, usage.MAP_READ | usage.COPY_DST);
        // WebGPU initializes storage to zero. A row is only modified by its
        // owner, so all steps within one batch update a single copy in place.
        const histories = Array.from({ length: multi ? 2 : 1 }, () =>
            allocate(historyBytes, usage.STORAGE | usage.COPY_SRC | usage.COPY_DST));
        const bindings = histories.map(history => states.map((state, i) => device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: [state, states[1-i], uniform, history].map((buffer, binding) => ({ binding, resource: { buffer } })),
        })));
        let trial = 0;
        async function run(dt, steps) {
            params[7] = dt;
            if (!Number.isFinite(params[7]) || params[7] <= 0) throw new RangeError("Invalid float32 step");
            device.queue.writeBuffer(uniform, 0, params);
            device.queue.writeBuffer(states[0], 0, committed);
            const encoder = device.createCommandEncoder();
            // Retry from the last successful batch even if the prior dispatch
            // wrote partial history before a particle failed validation.
            if (multi) encoder.copyBufferToBuffer(histories[1-trial], 0, histories[trial], 0, historyBytes);
            const pass = encoder.beginComputePass();
            pass.setPipeline(pipeline);
            for (let i = 0; i < steps; i++) {
                pass.setBindGroup(0, bindings[trial][i % 2]);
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
                    const k = 12 * i;
                    if (result[k+3] !== 0) throw new RangeError("Invalid DEM particle state");
                    data.set(result.subarray(k, k+3), i * 6);
                    data.set(result.subarray(k+4, k+7), i * 6 + 3);
                }
                if (!result.every(Number.isFinite)) throw new RangeError("Nonfinite DEM result");
                committed.set(result);
                if (multi) trial = 1 - trial;
                return data;
            } finally {
                readback.unmap();
            }
        }
        function angularVelocity(id) {
            if (!Number.isInteger(id) || id < 0 || id >= count) throw new RangeError("Invalid particle index");
            return Array.from(committed.subarray(12 * id + 8, 12 * id + 11));
        }
        return { run, dispose, angularVelocity };
    } catch (error) {
        dispose();
        throw error;
    }
}
