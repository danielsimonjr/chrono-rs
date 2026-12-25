// WebGPU driver of the ray-traced sensors. The Wasm module packs the scene and
// the rays for rays-shader.mjs and applies the image, as described in
// rust/src/rays/device.rs. rust/gpu/src/rays.rs records the same commands.
import { shader } from "./rays-shader.mjs";

export async function rayTracer(host, providedDevice) {
    let setup = host.setup();
    const device = providedDevice ?? await (await globalThis.navigator?.gpu?.requestAdapter())?.requestDevice();
    if (!device) throw new Error("WebGPU unavailable. Use the wasm backend or provide a GPUDevice.");
    const { limits, queue } = device;
    const usage = GPUBufferUsage;
    let scene = [];
    function allocate(size, use) {
        if (size > Math.min(limits.maxBufferSize, limits.maxStorageBufferBindingSize)) {
            throw new RangeError("Ray tracing buffer exceeds device limits");
        }
        return device.createBuffer({ size, usage: use });
    }
    function upload(data, use = usage.STORAGE) {
        const buffer = allocate(data.length, use | usage.COPY_DST);
        queue.writeBuffer(buffer, 0, data);
        return buffer;
    }
    function dispose() {
        for (const buffer of scene) buffer.destroy();
        if (!providedDevice) device.destroy();
    }
    // Nodes, objects, triangles, corners and materials: bindings 1 to 5. The images: binding 8.
    function load() {
        const loaded = [];
        try {
            loaded.push(upload(setup.nodes));
            loaded.push(allocate(setup.objects, usage.STORAGE | usage.COPY_DST));
            for (const part of [setup.triangles, setup.corners, setup.materials, setup.texels]) loaded.push(upload(part));
        } catch (error) {
            for (const buffer of loaded) buffer.destroy();
            throw error;
        }
        for (const buffer of scene) buffer.destroy();
        scene = loaded;
    }
    // Pack the scene again after its meshes have changed.
    function refresh() {
        setup = host.setup();
        load();
    }
    const pipelines = new Map();
    let module;
    try {
        load();
        module = device.createShaderModule({ code: shader });
    } catch (error) {
        dispose();
        throw error;
    }
    function pipeline(entryPoint) {
        if (!pipelines.has(entryPoint)) {
            pipelines.set(entryPoint, device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint } }));
        }
        return pipelines.get(entryPoint);
    }

    // Trace the rays of a job and return the bytes of its image.
    async function run(entry, job) {
        // An entry point with a state runs after `trace` in each pass.
        const names = job.state ? ["trace", entry] : [entry];
        const bindings = job.state ? [[0, 1, 2, 3, 6, 9], [0, 2, 3, 4, 5, 6, 7, 8, 9]] : [[0, 1, 2, 3, 4, 5, 6, 7, 8]];
        const pipelines = await Promise.all(names.map(pipeline));
        queue.writeBuffer(scene[0], 0, job.nodes);
        queue.writeBuffer(scene[1], 0, job.objects);
        const size = 4 * job.rays * job.stride;
        const own = [upload(job.parameters, usage.UNIFORM), upload(job.table)];
        try {
            const image = allocate(size, usage.STORAGE | usage.COPY_SRC);
            own.push(image);
            const readback = allocate(size, usage.MAP_READ | usage.COPY_DST);
            own.push(readback);
            // Four words, which start with the number of complete rays and of passes, then the state of each ray.
            const state = allocate(16 + 4 * job.state * Math.min(job.chunk, job.rays), usage.STORAGE | usage.COPY_SRC | usage.COPY_DST);
            own.push(state);
            const complete = allocate(8, usage.MAP_READ | usage.COPY_DST);
            own.push(complete);
            const buffers = [own[0], ...scene.slice(0, 5), own[1], image, scene[5], state];
            const groups = pipelines.map((compute, i) => device.createBindGroup({
                layout: compute.getBindGroupLayout(0),
                entries: bindings[i].map(binding => ({ binding, resource: { buffer: buffers[binding] } })),
            }));
            for (let first = 0; first < job.rays; first += job.chunk) {
                const count = Math.min(job.chunk, job.rays - first);
                queue.writeBuffer(own[0], 4, new Uint32Array([first]));
                for (let ready = 0, start = true; ready < count; start = false) {
                    const encoder = device.createCommandEncoder();
                    if (start) encoder.clearBuffer(state);
                    const pass = encoder.beginComputePass();
                    for (let i = 0; i < job.passes * pipelines.length; i++) {
                        pass.setPipeline(pipelines[i % pipelines.length]);
                        pass.setBindGroup(0, groups[i % pipelines.length]);
                        pass.dispatchWorkgroups(Math.ceil(count / 64));
                    }
                    pass.end();
                    encoder.copyBufferToBuffer(state, 0, complete, 0, 8);
                    if (first + count >= job.rays) encoder.copyBufferToBuffer(image, 0, readback, 0, size);
                    queue.submit([encoder.finish()]);
                    ready = count;
                    if (job.state) {
                        await complete.mapAsync(GPUMapMode.READ);
                        const [finished, passes] = new Uint32Array(complete.getMappedRange());
                        // An invalid buffer or command does not reject a promise.
                        if (passes === 0) throw new Error("The GPU refused the passes of the camera");
                        ready = finished;
                        complete.unmap();
                    }
                }
            }
            await readback.mapAsync(GPUMapMode.READ);
            const data = new Uint8Array(readback.getMappedRange()).slice();
            readback.unmap();
            return data;
        } finally {
            for (const buffer of own) buffer.destroy();
        }
    }
    return { run, refresh, dispose };
}
