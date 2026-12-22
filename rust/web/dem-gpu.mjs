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
        const pipeline = await build("main");
        const cellPipelines = await Promise.all(["countCells", "scanCells", "fillCells"].map(build));
        const spherePipeline = layout.prefix > layout.spheres ? await build("updateSpheres") : null;
        const usage = GPUBufferUsage, storage = usage.STORAGE | usage.COPY_DST | usage.COPY_SRC;
        const states = [0, 1].map(() => allocate(layout.state, storage));
        const parameters = allocate(layout.parameters, usage.UNIFORM | usage.COPY_DST);
        const walls = allocate(layout.walls, storage);
        const readback = allocate(layout.readback, usage.MAP_READ | usage.COPY_DST);
        // A new buffer is zero, which is the state that main leaves behind.
        const grid = allocate(layout.grid, storage);
        // Only the committed copy matters before the first run.
        const histories = Array.from({ length: layout.histories }, () => allocate(layout.history, storage));
        for (const copy of histories) queue.writeBuffer(copy, 0, history);
        queue.writeBuffer(walls, layout.triangles, triangles);
        const bindings = histories.map(copy => states.map((state, i) => bind(pipeline,
            [[0, state], [1, states[1 - i]], [2, parameters], [3, copy], [4, walls], [5, grid]])));
        // scanCells takes only the number of grains from the state and does
        // not read the parameters.
        const cellBindings = cellPipelines.map((cells, k) => states.map(state =>
            bind(cells, k === 1 ? [[0, state], [5, grid]] : [[0, state], [2, parameters], [5, grid]])));
        // The shader takes only the number of grains from the state.
        const sphereBindings = spherePipeline && bind(spherePipeline, [[0, states[0]], [2, parameters], [4, walls]]);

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
                const pass = encoder.beginComputePass();
                function updateSpheres() {
                    if (!spherePipeline) return;
                    pass.setPipeline(spherePipeline);
                    pass.setBindGroup(0, sphereBindings);
                    pass.dispatchWorkgroups(1);
                }
                if (start === 0) updateSpheres();
                for (let i = start; i < end; i++) {
                    cellPipelines.forEach((cells, k) => {
                        pass.setPipeline(cells);
                        pass.setBindGroup(0, cellBindings[k][i % 2]);
                        pass.dispatchWorkgroups(k === 1 ? 1 : layout.groups);
                    });
                    pass.setPipeline(pipeline);
                    pass.setBindGroup(0, bindings[trial][i % 2]);
                    pass.dispatchWorkgroups(layout.groups);
                    updateSpheres();
                }
                pass.end();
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
