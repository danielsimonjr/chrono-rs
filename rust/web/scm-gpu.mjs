// WebGPU driver of the SCM soil contact at hit nodes. The Wasm module packs the hits for
// scm-shader.mjs, checks the f32 range and the readback, as described in rust/src/soil/device.rs.
// rust/gpu/src/scm.rs records the same commands.
import { shader } from "./scm-shader.mjs";

// host is the object of createSoilNode, whose soil applies to every hit. hits follow its gpuPack.
// Returns one result per hit, as host.step() returns them.
export async function gpuSoilContact(host, dt, hits, providedDevice) {
    const setup = host.gpuPack(dt, hits);
    const device = providedDevice ?? await (await globalThis.navigator?.gpu?.requestAdapter())?.requestDevice();
    if (!device) throw new Error("WebGPU unavailable. Use createSoilNode().step or provide a GPUDevice.");
    const buffers = [];
    const allocate = (size, usage) => {
        const buffer = device.createBuffer({ size, usage });
        buffers.push(buffer);
        return buffer;
    };
    try {
        const { limits, queue } = device, n = setup.count, groups = Math.ceil(n / 64);
        if (setup.hits.byteLength > limits.maxStorageBufferBindingSize || groups > limits.maxComputeWorkgroupsPerDimension) {
            throw new RangeError("SCM hit count exceeds device limits");
        }
        const usage = GPUBufferUsage;
        const uniform = allocate(setup.parameters.byteLength, usage.UNIFORM | usage.COPY_DST);
        queue.writeBuffer(uniform, 0, setup.parameters);
        const input = allocate(setup.hits.byteLength, usage.STORAGE | usage.COPY_DST);
        queue.writeBuffer(input, 0, setup.hits);
        const output = allocate(32 * n, usage.STORAGE | usage.COPY_SRC);
        const readback = allocate(32 * n, usage.MAP_READ | usage.COPY_DST);
        const module = device.createShaderModule({ code: shader });
        const pipeline = await device.createComputePipelineAsync({ layout: "auto", compute: { module, entryPoint: "soilContact" } });
        const bindings = device.createBindGroup({
            layout: pipeline.getBindGroupLayout(0),
            entries: [uniform, input, output].map((buffer, binding) => ({ binding, resource: { buffer } })),
        });
        const encoder = device.createCommandEncoder();
        const pass = encoder.beginComputePass();
        pass.setPipeline(pipeline);
        pass.setBindGroup(0, bindings);
        pass.dispatchWorkgroups(groups);
        pass.end();
        encoder.copyBufferToBuffer(output, 0, readback, 0, 32 * n);
        queue.submit([encoder.finish()]);
        await readback.mapAsync(GPUMapMode.READ, 0, 32 * n);
        const floats = new Float32Array(readback.getMappedRange(0, 32 * n).slice(0));
        readback.unmap();
        return host.gpuUnpack(floats, hits);
    } finally {
        for (const buffer of buffers) buffer.destroy();
        if (!providedDevice) device.destroy();
    }
}
