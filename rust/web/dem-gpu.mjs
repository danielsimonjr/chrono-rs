// WebGPU backend for equal-radius, equal-mass particles.
// Keep committed particles on the host and optional contact history on the GPU.
import { shader } from "./dem-shader.mjs";

// Match Particle and Parameters in dem-shader.mjs, in float32 elements.
const stride = 20, boundaryOffset = 36, boundaryStride = 8, maxBoundaries = 64, maxSteps = 4096;
const sphereStride = 20; // center, velocity, spin, force and torque as aligned vec4s

const finite32 = x => Number.isFinite(x) && Number.isFinite(Math.fround(x));
function motion(origin, velocity) {
    if (![origin, velocity].every(v => v?.length === 3 && Array.from(v).every(finite32))) {
        throw new RangeError("Invalid DEM boundary motion");
    }
    return { position: [...origin], velocity: [...velocity] };
}

function validClip(lo, hi) {
    return finite32(lo) && finite32(hi) && Math.fround(lo) < Math.fround(hi);
}

export async function gpuSolver(options, initial, providedDevice) {
    const { radius, mass, stiffness, damping, gravity, min, max } = options;
    const count = initial.length / 6;
    const { integrator = 0, fixed } = options;
    if (![0, 1, 2, 3].includes(integrator) || !Number.isInteger(count) || count <= 0 ||
        (fixed !== undefined && (!(fixed instanceof Uint8Array) || fixed.length !== count || fixed.some(x => x > 1)))) {
        throw new RangeError("Invalid DEM integrator or fixed particle flags");
    }
    const { planes = [], cylinders = [], cones = [], spheres = [] } = options;
    if (![planes, cylinders, cones, spheres].every(Array.isArray) ||
        planes.length + cylinders.length + cones.length + spheres.length > maxBoundaries) {
        throw new RangeError("Invalid DEM boundary count");
    }
    const planeCount = planes.length, cylinderCount = cylinders.length, coneCount = cones.length;
    // Wasm supplies normalized normals. Keep a private double-precision copy
    // of the prescribed motion and stage one batch at a time in float32.
    const boundaries = Array.from(planes, p => {
        if (p?.normal?.length !== 3 || !Array.from(p.normal).every(finite32)
            || Math.abs(Math.hypot(...p.normal) - 1) > 1e-6 || !finite32(p.spin)) {
            throw new RangeError("Invalid DEM plane");
        }
        return { ...motion(p.position, p.velocity), normal: [...p.normal], spin: p.spin };
    });
    for (const c of cylinders) {
        if (!finite32(c?.radius) || Math.fround(c.radius) <= 0 || !finite32(c.spin) || typeof c.outward !== "boolean") {
            throw new RangeError("Invalid DEM cylinder");
        }
        boundaries.push({ ...motion(c.center, c.velocity), radius: c.radius, spin: c.spin, outward: c.outward });
    }
    for (const c of cones) {
        if (!finite32(c?.slope) || Math.fround(c.slope) === 0 || !validClip(c.hmin, c.hmax) || typeof c.outward !== "boolean") {
            throw new RangeError("Invalid DEM cone");
        }
        boundaries.push({ ...motion(c.tip, c.velocity), slope: c.slope, hmin: c.hmin, hmax: c.hmax, outward: c.outward });
    }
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
    const params = new Float32Array(boundaryOffset + maxBoundaries * boundaryStride);
    params.set([radius, mass, stiffness, damping, ...gravity, 0, ...min, pair, ...max, wall,
        coefficient, kt, gamma, Number(multi),
        pairE, pairG, pairBeta, radius / 2, wallE, wallG, wallBeta, radius,
        cohesion, adhesion, integrator, planeCount, cylinderCount, coneCount, spheres.length]);
    boundaries.forEach((b, i) => {
        let shape;
        if (b.normal) {
            shape = [...b.normal, b.spin];
        } else if (b.radius) {
            shape = [b.radius, b.outward ? 1 : -1, 0, b.spin];
        } else {
            // Radial/vertical components of the unit cone normal. The cone's
            // orientation flag reverses only the spring, never the damping.
            const length = Math.hypot(1, b.slope);
            shape = [-b.slope / length, 1 / length, b.outward ? -1 : 1, b.slope];
        }
        params.set([...shape, ...b.velocity, 0], boundaryOffset + i * boundaryStride);
    });
    const sphereCount = spheres.length;
    const sphereState = new Float32Array(sphereCount * sphereStride);
    const sphereInputs = Array.from(spheres, (s, i) => {
        if (![s?.radius, s?.mass].every(v => finite32(v) && Math.fround(v) > 0) ||
            ![s.center, s.velocity, s.angularVelocity].every(v => v?.length === 3 && Array.from(v).every(finite32)) ||
            typeof s.outward !== "boolean" || typeof s.fixed !== "boolean" ||
            !finite32(Math.fround(radius) + Math.fround(s.radius))) {
            throw new RangeError("Invalid DEM boundary sphere");
        }
        // Material contact uses the reduced mass even for a fixed sphere.
        // Evaluate these constants in double precision before narrowing once.
        const effectiveMass = material ? mass * s.mass / (mass + s.mass) : mass;
        const inertia = s.fixed ? 1 : 0.4 * s.mass * s.radius ** 2;
        if (![effectiveMass, inertia].every(v => finite32(v) && Math.fround(v) > 0)) {
            throw new RangeError("DEM sphere mass or inertia outside float32 limits");
        }
        params.set([s.radius, s.mass, s.outward ? -1 : 1, Number(s.fixed), effectiveMass, inertia, 0, 0],
            boundaryOffset + (boundaries.length + i) * boundaryStride);
        const k = i * sphereStride;
        sphereState.set(s.center, k);
        sphereState.set(s.velocity, k + 4);
        sphereState.set(s.angularVelocity, k + 8);
        return { radius: s.radius, mass: s.mass, fixed: s.fixed, outward: s.outward,
            center: [...s.center], velocity: [...s.velocity], angularVelocity: [...s.angularVelocity] };
    });
    // Each particle owns one row of ordered pair and wall displacements.
    // Bound both GPU copies together to 64 MiB. Single-step uses a dummy vec4.
    const historyBytes = multi ? 16 * count * (count + wallCount + sphereCount) : 16;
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
        // The readback prefix includes ordinary wall reactions and sphere
        // states. Per-grain force and torque contributions stay on the GPU.
        const prefixBytes = reactionBytes + sphereState.byteLength;
        const sampleOffset = prefixBytes + count * sphereCount * 32;
        // Each dispatch has one vec4 per origin followed by one per cone for
        // its world-Z clip bounds. At most 8 MiB, absent for box-only jobs.
        const sampleStride = 4 * (boundaries.length + coneCount);
        const samples = new Float32Array(sampleStride * maxSteps);
        const wallBytes = sampleOffset + samples.byteLength;
        const groups = Math.ceil(count / 64);
        const limits = device.limits;
        if (Math.max(size, wallBytes, historyBytes) > limits.maxStorageBufferBindingSize ||
            Math.max(size + prefixBytes, wallBytes, historyBytes, params.byteLength) > limits.maxBufferSize ||
            params.byteLength > limits.maxUniformBufferBindingSize ||
            groups > limits.maxComputeWorkgroupsPerDimension || limits.maxStorageBuffersPerShaderStage < 4) {
            throw new RangeError("Particle count exceeds device limits");
        }
        const module = device.createShaderModule({ code: shader });
        const build = entryPoint => device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint } });
        const pipeline = await build("main");
        const spherePipeline = sphereCount ? await build("updateSpheres") : null;
        const usage = GPUBufferUsage;
        const states = [0, 1].map(() => allocate(size, usage.STORAGE | usage.COPY_DST | usage.COPY_SRC));
        const uniform = allocate(params.byteLength, usage.UNIFORM | usage.COPY_DST);
        const walls = allocate(wallBytes, usage.STORAGE | usage.COPY_SRC | usage.COPY_DST);
        const readback = allocate(size + prefixBytes, usage.MAP_READ | usage.COPY_DST);
        const sphereBindings = spherePipeline && device.createBindGroup({
            layout: spherePipeline.getBindGroupLayout(0),
            entries: [
                { binding: 0, resource: { buffer: states[0] } }, // grain count from arrayLength
                { binding: 2, resource: { buffer: uniform } },
                { binding: 4, resource: { buffer: walls } },
            ],
        });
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
            const endpoints = boundaries.map((b, i) => {
                const next = { ...b, position: b.position.slice() };
                const delta = b.velocity.map(v => dt * v);
                for (let step = 0; step < steps; step++) {
                    const k = step * sampleStride + 4 * i;
                    for (let j = 0; j < 3; j++) {
                        samples[k + j] = next.position[j];
                        next.position[j] += delta[j];
                    }
                    if (b.slope !== undefined) {
                        // Cones are last, so their clip records follow their
                        // tip records by exactly the number of cones.
                        const clip = k + 4 * coneCount;
                        samples[clip] = next.hmin;
                        samples[clip + 1] = next.hmax;
                        next.hmin += delta[2];
                        next.hmax += delta[2];
                        if (!validClip(next.hmin, next.hmax)) throw new RangeError("Invalid float32 cone bounds");
                    }
                }
                // Each component moves monotonically from a valid start.
                if (!next.position.every(finite32)) {
                    throw new RangeError("DEM boundary motion exceeds float32 limits");
                }
                return next;
            });
            device.queue.writeBuffer(walls, sampleOffset, samples, 0, sampleStride * steps);
            return endpoints;
        }
        let trial = 0, stepped = false;
        async function run(dt, steps) {
            params[7] = dt;
            if (!Number.isFinite(params[7]) || params[7] <= 0) throw new RangeError("Invalid float32 step");
            if (!Number.isInteger(steps) || steps < 1 || steps > maxSteps) throw new RangeError("Invalid DEM step count");
            params[35] = steps;
            const nextBoundaries = boundaries.length ? stageMotion(dt, steps) : null;
            if (sphereCount) device.queue.writeBuffer(walls, reactionBytes, sphereState);
            device.queue.writeBuffer(uniform, 0, params);
            device.queue.writeBuffer(states[0], 0, committed);
            const encoder = device.createCommandEncoder();
            // Retry from the last successful batch even if the prior dispatch
            // wrote partial history before a particle failed validation.
            if (multi) encoder.copyBufferToBuffer(histories[1-trial], 0, histories[trial], 0, historyBytes);
            const pass = encoder.beginComputePass();
            // The initial sphere dispatch advances using the committed loads.
            // Subsequent dispatches reduce grain reactions and advance again
            // unless this was the final step. Nothing is read back in between.
            function updateSpheres() {
                pass.setPipeline(spherePipeline);
                pass.setBindGroup(0, sphereBindings);
                pass.dispatchWorkgroups(1);
            }
            if (sphereCount) updateSpheres();
            else pass.setPipeline(pipeline);
            for (let i = 0; i < steps; i++) {
                if (sphereCount) pass.setPipeline(pipeline);
                pass.setBindGroup(0, bindings[trial][i % 2]);
                pass.dispatchWorkgroups(groups);
                if (sphereCount) updateSpheres();
            }
            pass.end();
            encoder.copyBufferToBuffer(states[steps % 2], 0, readback, 0, size);
            encoder.copyBufferToBuffer(walls, 0, readback, size, prefixBytes);
            device.queue.submit([encoder.finish()]);
            await readback.mapAsync(GPUMapMode.READ);
            try {
                const mapped = readback.getMappedRange();
                const result = new Float32Array(mapped, 0, committed.length);
                const forces = new Float32Array(mapped, size, count * reactionStride);
                const nextSpheres = new Float32Array(mapped, size + reactionBytes, sphereState.length);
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
                for (let k = 0; k < nextSpheres.length; k += sphereStride) {
                    if (nextSpheres[k+3] !== 0 || nextSpheres[k+7] !== 0) throw new RangeError("Invalid DEM sphere state");
                }
                if (!result.every(Number.isFinite) || !totals.every(Number.isFinite) || !nextSpheres.every(Number.isFinite)) {
                    throw new RangeError("Nonfinite DEM result");
                }
                committed.set(result);
                sphereState.set(nextSpheres);
                stepped = true;
                if (nextBoundaries) {
                    // acceleration.w counts dispatches since the batch started.
                    for (let k = 15; k < committed.length; k += stride) committed[k] = 0;
                    nextBoundaries.forEach((b, i) => { boundaries[i] = b; });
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
        function boundary(id, start, length) {
            if (!Number.isInteger(id) || id < 0 || id >= length) throw new RangeError("Invalid DEM boundary ID");
            const { position, normal, velocity, ...shape } = boundaries[start + id];
            const k = 3 * (6 + start + id);
            const state = { ...shape, velocity: velocity.slice(), force: Array.from(reactions.subarray(k, k + 3)) };
            if (normal) return { ...state, position: position.slice(), normal: normal.slice() };
            if (shape.radius) return { ...state, center: position.slice() };
            return { ...state, tip: position.slice() };
        }
        function sphere(id) {
            if (!Number.isInteger(id) || id < 0 || id >= sphereCount) throw new RangeError("Invalid DEM sphere ID");
            const s = sphereInputs[id], k = sphereStride * id;
            const read = offset => Array.from(sphereState.subarray(k + offset, k + offset + 3));
            const prescribed = !stepped || s.fixed;
            return { ...s, center: prescribed ? s.center.slice() : read(0),
                velocity: prescribed ? s.velocity.slice() : read(4),
                angularVelocity: prescribed ? s.angularVelocity.slice() : read(8),
                force: read(12), torque: read(16) };
        }
        return { run, dispose, angularVelocity, wallForces: () => reactions.slice(0, 18),
            plane: id => boundary(id, 0, planeCount),
            cylinder: id => boundary(id, planeCount, cylinderCount),
            cone: id => boundary(id, planeCount + cylinderCount, coneCount),
            sphere,
        };
    } catch (error) {
        dispose();
        throw error;
    }
}
