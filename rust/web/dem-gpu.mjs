// WebGPU backend for equal-radius, equal-mass particles.
// Keep committed particles on the host and optional contact history on the GPU.
import { shader } from "./dem-shader.mjs";

// Match Particle and Parameters in dem-shader.mjs, in float32 elements.
const stride = 20, planeOffset = 32, planeStride = 8, maxPlanes = 64, maxSteps = 4096;

export async function gpuSolver(options, initial, providedDevice) {
    const { radius, mass, stiffness, damping, gravity, min, max } = options;
    const count = initial.length / 6;
    const { integrator = 0, fixed } = options;
    if (![0, 1, 2, 3].includes(integrator) || !Number.isInteger(count) || count <= 0 ||
        (fixed !== undefined && (!(fixed instanceof Uint8Array) || fixed.length !== count || fixed.some(x => x > 1)))) {
        throw new RangeError("Invalid DEM integrator or fixed particle flags");
    }
    const { planes = [] } = options;
    if (!Array.isArray(planes) || planes.length > maxPlanes) throw new RangeError("Invalid DEM plane count");
    // Wasm supplies normalized normals. Keep a private double-precision copy
    // of the prescribed motion and stage one batch at a time in float32.
    const boundaries = Array.from(planes, p => {
        if (![p?.position, p?.normal, p?.velocity].every(v => v?.length === 3 && Array.from(v).every(Number.isFinite))
            || !Array.from(p.position).every(x => Number.isFinite(Math.fround(x)))
            || Math.abs(Math.hypot(...p.normal) - 1) > 1e-6 || !Number.isFinite(p.spin)) {
            throw new RangeError("Invalid DEM plane");
        }
        return { position: [...p.position], normal: [...p.normal], velocity: [...p.velocity], spin: p.spin };
    });
    // Each reaction occupies one vec4 per particle. The six box faces come first.
    const wallCount = 6 + boundaries.length, reactionStride = 4 * wallCount;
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
    const params = new Float32Array(planeOffset + maxPlanes * planeStride);
    params.set([radius, mass, stiffness, damping, ...gravity, 0, ...min, pair, ...max, wall,
        coefficient, kt, gamma, Number(multi),
        pairE, pairG, pairBeta, radius / 2, wallE, wallG, wallBeta, radius,
        cohesion, adhesion, integrator, boundaries.length]);
    boundaries.forEach(({ normal, velocity, spin }, i) => {
        params.set([...normal, spin, ...velocity, 0], planeOffset + i * planeStride);
    });
    // Each particle owns one row of ordered pair and wall displacements.
    // Bound both GPU copies together to 64 MiB. Single-step uses a dummy vec4.
    const historyBytes = multi ? 16 * count * (count + wallCount) : 16;
    if (historyBytes > 32 * 1024 * 1024) {
        throw new RangeError("WebGPU multi-step DEM history exceeds 64 MiB");
    }
    const { spins } = options;
    if ((spins !== undefined && spins.length !== 3 * count) || params.subarray(16, 19).some(x => x < 0)) {
        throw new RangeError("Invalid DEM spin or friction");
    }
    // Linear and angular acceleration start at zero. Both travel with the
    // particle state so retrying a rejected Chung batch restores its history.
    const committed = new Float32Array(count * stride);
    const reactions = new Float64Array(3 * wallCount);
    for (let i = 0; i < count; i++) {
        const k = stride * i;
        committed.set(initial.subarray(i * 6, i * 6 + 3), k);
        committed.set(initial.subarray(i * 6 + 3, i * 6 + 6), k + 4);
        committed[k + 7] = fixed?.[i] ?? 0;
        if (spins) committed.set(spins.subarray(i * 3, i * 3 + 3), k + 8);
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
        const reactionBytes = count * reactionStride * Float32Array.BYTES_PER_ELEMENT;
        // Follow the reaction rows with a read-only table of plane origins.
        // At most 64 planes x 4096 dispatches x 16 bytes, absent for box-only jobs.
        const samples = new Float32Array(4 * boundaries.length * maxSteps);
        const wallBytes = reactionBytes + samples.byteLength;
        const groups = Math.ceil(count / 64);
        const limits = device.limits;
        if (Math.max(size, wallBytes, historyBytes) > limits.maxStorageBufferBindingSize ||
            Math.max(size + reactionBytes, wallBytes, historyBytes, params.byteLength) > limits.maxBufferSize ||
            params.byteLength > limits.maxUniformBufferBindingSize ||
            groups > limits.maxComputeWorkgroupsPerDimension || limits.maxStorageBuffersPerShaderStage < 4) {
            throw new RangeError("Particle count exceeds device limits");
        }
        const pipeline = await device.createComputePipelineAsync({
            layout: "auto", compute: { module: device.createShaderModule({ code: shader }), entryPoint: "main" },
        });
        const usage = GPUBufferUsage;
        const states = [0, 1].map(() => allocate(size, usage.STORAGE | usage.COPY_DST | usage.COPY_SRC));
        const uniform = allocate(params.byteLength, usage.UNIFORM | usage.COPY_DST);
        const walls = allocate(wallBytes, usage.STORAGE | usage.COPY_SRC | usage.COPY_DST);
        const readback = allocate(size + reactionBytes, usage.MAP_READ | usage.COPY_DST);
        // WebGPU initializes storage to zero. A row is only modified by its
        // owner, so all steps within one batch update a single copy in place.
        const histories = Array.from({ length: multi ? 2 : 1 }, () =>
            allocate(historyBytes, usage.STORAGE | usage.COPY_SRC | usage.COPY_DST));
        const bindings = histories.map(history => states.map((state, i) => device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: [state, states[1-i], uniform, history, walls].map((buffer, binding) => ({ binding, resource: { buffer } })),
        })));
        function stageMotion(dt, steps) {
            // Match Rust's repeated f64 additions. Narrow each pre-step origin
            // only when storing the sample so grouping steps cannot change a gap.
            const endpoints = boundaries.map(({ position, velocity }, plane) => {
                const next = position.slice();
                const delta = velocity.map(v => dt * v);
                for (let step = 0; step < steps; step++) {
                    const k = 4 * (step * boundaries.length + plane);
                    for (let j = 0; j < 3; j++) {
                        samples[k + j] = next[j];
                        next[j] += delta[j];
                    }
                }
                // Each component moves monotonically from a valid start.
                if (!next.every(x => Number.isFinite(Math.fround(x)))) {
                    throw new RangeError("DEM plane motion exceeds float32 limits");
                }
                return next;
            });
            device.queue.writeBuffer(walls, reactionBytes, samples, 0, 4 * boundaries.length * steps);
            return endpoints;
        }
        let trial = 0;
        async function run(dt, steps) {
            params[7] = dt;
            if (!Number.isFinite(params[7]) || params[7] <= 0) throw new RangeError("Invalid float32 step");
            if (!Number.isInteger(steps) || steps < 1 || steps > maxSteps) throw new RangeError("Invalid DEM step count");
            const nextPositions = boundaries.length ? stageMotion(dt, steps) : null;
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
            encoder.copyBufferToBuffer(walls, 0, readback, size, reactionBytes);
            device.queue.submit([encoder.finish()]);
            await readback.mapAsync(GPUMapMode.READ);
            try {
                const mapped = readback.getMappedRange();
                const result = new Float32Array(mapped, 0, committed.length);
                const forces = new Float32Array(mapped, size);
                const totals = new Float64Array(reactions.length);
                const data = new Float64Array(initial);
                for (let i = 0; i < count; i++) {
                    const k = stride * i;
                    if (result[k+3] !== 0) throw new RangeError("Invalid DEM particle state");
                    // Preserve the supplied double-precision fixed snapshots.
                    if (!result[k+7]) {
                        data.set(result.subarray(k, k+3), i * 6);
                        data.set(result.subarray(k+4, k+7), i * 6 + 3);
                    }
                    // Only the last dispatch's reactions, in particle order.
                    for (let side = 0; side < wallCount; side++) {
                        const start = i * reactionStride + side * 4;
                        for (let j = 0; j < 3; j++) totals[side * 3 + j] += forces[start + j];
                    }
                }
                if (!result.every(Number.isFinite) || !totals.every(Number.isFinite)) {
                    throw new RangeError("Nonfinite DEM result");
                }
                committed.set(result);
                if (nextPositions) {
                    // acceleration.w counts dispatches since the batch started.
                    for (let k = 15; k < committed.length; k += stride) committed[k] = 0;
                    nextPositions.forEach((position, i) => { boundaries[i].position = position; });
                }
                reactions.set(totals);
                if (multi) trial = 1 - trial;
                return data;
            } finally {
                readback.unmap();
            }
        }
        function angularVelocity(id) {
            if (!Number.isInteger(id) || id < 0 || id >= count) throw new RangeError("Invalid particle index");
            const k = stride * id;
            if (committed[k+7] && spins) return Array.from(spins.subarray(3 * id, 3 * id + 3));
            return Array.from(committed.subarray(k + 8, k + 11));
        }
        function plane(id) {
            if (!Number.isInteger(id) || id < 0 || id >= boundaries.length) throw new RangeError("Invalid DEM plane ID");
            const { position, normal, velocity, spin } = boundaries[id];
            const k = 3 * (6 + id);
            return { position: position.slice(), normal: normal.slice(), velocity: velocity.slice(), spin,
                force: Array.from(reactions.subarray(k, k + 3)) };
        }
        return { run, dispose, angularVelocity, plane, wallForces: () => reactions.slice(0, 18) };
    } catch (error) {
        dispose();
        throw error;
    }
}
