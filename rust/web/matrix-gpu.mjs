// Optional f32 compute path for compact Chrono Mat32 records.
import { shader } from "./matrix-shader.mjs";

// Entry points in the operation order of createRectangularBatch.
const products = ["multiplyVector", "symmetricMultiply", "transposeProduct", "conjugate"];

export async function rectangularGpu(device) {
    const owned = !device;
    if (owned) {
        const adapter = await globalThis.navigator?.gpu?.requestAdapter();
        if (!adapter) throw new Error("WebGPU unavailable. Provide a GPUDevice or select the wasm backend.");
        device = await adapter.requestDevice();
    }
    function dispose() {
        if (owned) device.destroy();
    }
    let pipelines;
    try {
        const module = device.createShaderModule({ code: shader });
        pipelines = await Promise.all(products.map(entryPoint => device.createComputePipelineAsync({
            layout: "auto", compute: { module, entryPoint },
        })));
    } catch (error) {
        dispose();
        throw error;
    }
    async function run(code, left, right) {
        if (!left.length) return new Float32Array();
        const records = left.length / 6;
        const size = records * (code === 1 ? 6 : 3) * 4;
        const allocated = [];
        function buffer(size, usage) {
            const b = device.createBuffer({ size, usage });
            allocated.push(b);
            return b;
        }
        function upload(data) {
            const b = buffer(data.byteLength, GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST);
            device.queue.writeBuffer(b, 0, data);
            return b;
        }
        try {
            const output = buffer(size, GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_SRC);
            const readback = buffer(size, GPUBufferUsage.MAP_READ | GPUBufferUsage.COPY_DST);
            const pipeline = pipelines[code];
            const group = device.createBindGroup({
                layout: pipeline.getBindGroupLayout(0),
                entries: [upload(left), upload(right), output].map((buffer, binding) => ({
                    binding, resource: { buffer },
                })),
            });
            const encoder = device.createCommandEncoder();
            const pass = encoder.beginComputePass();
            pass.setPipeline(pipeline);
            pass.setBindGroup(0, group);
            pass.dispatchWorkgroups(Math.ceil(records / 64));
            pass.end();
            encoder.copyBufferToBuffer(output, 0, readback, 0, size);
            device.queue.submit([encoder.finish()]);
            await readback.mapAsync(GPUMapMode.READ);
            const result = new Float32Array(readback.getMappedRange()).slice();
            readback.unmap();
            if (!result.every(Number.isFinite)) throw new RangeError("Nonfinite matrix product");
            return result;
        } finally {
            for (const resource of allocated) resource.destroy();
        }
    }
    return { run, dispose };
}
