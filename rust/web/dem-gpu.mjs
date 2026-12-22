// WebGPU driver of the granular solver. The Wasm module packs its state for
// dem-shader.mjs, checks the f32 range and applies the results, as described
// in rust/src/dem/device.rs. rust/gpu/src/dem.rs records the same commands.
import { shader } from "./dem-shader.mjs";

export async function gpuSolver(host, providedDevice) {
    const { layout, triangles, history } = host.setup();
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
        const { limits, queue } = device;
        const binding = Math.max(layout.state, layout.walls, layout.history, layout.grid);
        if (binding > limits.maxStorageBufferBindingSize
            || Math.max(binding, layout.readback) > limits.maxBufferSize
            || layout.groups > limits.maxComputeWorkgroupsPerDimension) {
            throw new RangeError("Particle count exceeds device limits");
        }
        const module = device.createShaderModule({ code: shader });
        const build = entryPoint => device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint } });
        const bind = (pipeline, entries) => device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: entries.map(([binding, buffer]) => ({ binding, resource: { buffer } })),
        });
        // The kernels of one step in their order, with their workgroups and the
        // bindings that they use. With boundary spheres, the last one is
        // updateSpheres. Without further contacts, addContacts integrates.
        const grains = layout.groups, boundaries = layout.walls > layout.samples;
        const spheres = layout.prefix > layout.spheres, meshes = layout.triangles > layout.meshLoads;
        const kernels = [
            ["countCells", grains, [0, 5]],
            ["scanCells", 1, [0, 5]],
            ["fillCells", grains, [0, 5]],
            ["addContacts", grains, [0, 1, 2, 3, 4, 5]],
            boundaries && ["addBoundaries", grains, [0, 1, 2, 3, 4]],
            spheres && ["addSpheres", grains, [0, 1, 2, 3, 4]],
            meshes && ["addMeshes", grains, [0, 1, 2, 3, 4]],
            (boundaries || spheres || meshes) && ["integrate", grains, [0, 1, 2]],
            spheres && ["updateSpheres", 1, [0, 2, 4]],
        ].filter(Boolean);
        const pipelines = await Promise.all(kernels.map(([entry]) => build(entry)));
        const usage = GPUBufferUsage, storage = usage.STORAGE | usage.COPY_DST | usage.COPY_SRC;
        const states = [0, 1].map(() => allocate(layout.state, storage));
        const parameters = allocate(layout.parameters, usage.UNIFORM | usage.COPY_DST);
        const walls = allocate(layout.walls, storage);
        const readback = allocate(layout.readback, usage.MAP_READ | usage.COPY_DST);
        // A new buffer is zero, which is the state that addContacts leaves behind.
        const grid = allocate(layout.grid, storage);
        // Only the committed copy matters before the first run.
        const histories = Array.from({ length: layout.histories }, () => allocate(layout.history, storage));
        for (const copy of histories) queue.writeBuffer(copy, 0, history);
        queue.writeBuffer(walls, layout.triangles, triangles);
        // Each bind group belongs to a history copy and to a parity of the step.
        const passes = kernels.map(([, groups, used], k) => ({
            pipeline: pipelines[k],
            groups,
            bindings: histories.map(copy => states.map((state, i) => {
                const all = [state, states[1 - i], parameters, copy, walls, grid];
                return bind(pipelines[k], used.map(binding => [binding, all[binding]]));
            })),
        }));

        let trial = 0;
        async function run(dt, steps) {
            const batch = host.begin(dt, steps);
            queue.writeBuffer(parameters, 0, batch.parameters);
            queue.writeBuffer(states[0], 0, batch.state);
            queue.writeBuffer(walls, layout.spheres, batch.spheres);
            queue.writeBuffer(walls, layout.samples, batch.samples);
            for (let start = 0; start < steps; start += layout.chunk) {
                const end = Math.min(steps, start + layout.chunk);
                const encoder = device.createCommandEncoder();
                // Retry from the last successful batch even if a failed one
                // left a partial history in the trial copy.
                if (start === 0 && histories.length === 2) {
                    encoder.copyBufferToBuffer(histories[1 - trial], 0, histories[trial], 0, layout.history);
                }
                const compute = encoder.beginComputePass();
                function dispatch({ pipeline, groups, bindings }, step) {
                    compute.setPipeline(pipeline);
                    compute.setBindGroup(0, bindings[trial][step % 2]);
                    compute.dispatchWorkgroups(groups);
                }
                if (start === 0 && spheres) dispatch(passes.at(-1), 0);
                for (let i = start; i < end; i++) {
                    for (const pass of passes) dispatch(pass, i);
                }
                compute.end();
                if (end === steps) {
                    const loads = layout.triangles - layout.meshLoads;
                    encoder.copyBufferToBuffer(states[steps % 2], 0, readback, 0, layout.state);
                    encoder.copyBufferToBuffer(walls, 0, readback, layout.state, layout.prefix);
                    if (loads) encoder.copyBufferToBuffer(walls, layout.meshLoads, readback, layout.state + layout.prefix, loads);
                }
                queue.submit([encoder.finish()]);
            }
            await readback.mapAsync(GPUMapMode.READ);
            let data;
            try {
                data = host.finish(new Uint8Array(readback.getMappedRange()));
            } finally {
                readback.unmap();
            }
            if (histories.length === 2) trial = 1 - trial;
            return data;
        }
        return { run, dispose };
    } catch (error) {
        dispose();
        throw error;
    }
}
