// WebGPU driver of the ray-traced sensors. The Wasm module packs the scene and
// the rays for rays-shader.mjs and applies the image, as described in
// rust/src/rays/device.rs. rust/gpu/src/rays.rs records the same commands.
import { shader } from "./rays-shader.mjs";

export async function rayTracer(host, providedDevice) {
    const setup = host.setup();
    const device = providedDevice ?? await (await globalThis.navigator?.gpu?.requestAdapter())?.requestDevice();
    if (!device) throw new Error("WebGPU unavailable. Use the wasm backend or provide a GPUDevice.");
    const { limits, queue } = device;
    const usage = GPUBufferUsage;
    const scene = [];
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
    const pipelines = new Map();
    let module;
    try {
        // Nodes, objects, triangles, corners and materials: bindings 1 to 5. The images: binding 8.
        scene.push(upload(setup.nodes), allocate(setup.objects, usage.STORAGE | usage.COPY_DST),
            upload(setup.triangles), upload(setup.corners), upload(setup.materials), upload(setup.texels));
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
        const compute = await pipeline(entry);
        queue.writeBuffer(scene[0], 0, job.nodes);
        queue.writeBuffer(scene[1], 0, job.objects);
        const size = 4 * job.rays * job.stride;
        const own = [upload(job.parameters, usage.UNIFORM), upload(job.table)];
        try {
            const image = allocate(size, usage.STORAGE | usage.COPY_SRC);
            own.push(image);
            const readback = allocate(size, usage.MAP_READ | usage.COPY_DST);
            own.push(readback);
            const group = device.createBindGroup({
                layout: compute.getBindGroupLayout(0),
                entries: [own[0], ...scene.slice(0, 5), own[1], image, scene[5]].map((buffer, binding) => ({ binding, resource: { buffer } })),
            });
            for (let first = 0; first < job.rays; first += job.chunk) {
                queue.writeBuffer(own[0], 4, new Uint32Array([first]));
                const encoder = device.createCommandEncoder();
                const pass = encoder.beginComputePass();
                pass.setPipeline(compute);
                pass.setBindGroup(0, group);
                pass.dispatchWorkgroups(Math.ceil(Math.min(job.chunk, job.rays - first) / 64));
                pass.end();
                if (first + job.chunk >= job.rays) encoder.copyBufferToBuffer(image, 0, readback, 0, size);
                queue.submit([encoder.finish()]);
            }
            await readback.mapAsync(GPUMapMode.READ);
            const data = new Uint8Array(readback.getMappedRange()).slice();
            readback.unmap();
            return data;
        } finally {
            for (const buffer of own) buffer.destroy();
        }
    }
    return { run, dispose };
}
