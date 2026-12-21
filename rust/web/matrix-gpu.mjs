// Optional f32 compute path for compact Chrono Mat32 records. Use storage
// arrays, since a WGSL array of vec3 would introduce a fourth lane.
const products = [
    `let v = a0 * b[2*i] + a1 * b[2*i+1];
     store3(3*i, v);`,
    `let s = symmetric(a0, a1);
     store3(j, s*b0);
     store3(j+3, s*b1);`,
    `lower(3*i, a0, a1, b0, b1);`,
    `let s = symmetric(b0, b1);
     lower(3*i, s*a0, s*a1, a0, a1);`,
];

function shader(code) {
    return `
@group(0) @binding(0) var<storage, read> a: array<f32>;
@group(0) @binding(1) var<storage, read> b: array<f32>;
@group(0) @binding(2) var<storage, read_write> out: array<f32>;

fn symmetric(p: vec3f, q: vec3f) -> mat3x3f {
    return mat3x3f(p, vec3f(p.y, q.x, q.y), vec3f(p.z, q.y, q.z));
}
fn store3(j: u32, v: vec3f) {
    out[j] = v.x;
    out[j+1] = v.y;
    out[j+2] = v.z;
}
fn lower(j: u32, x: vec3f, y: vec3f, u: vec3f, v: vec3f) {
    store3(j, vec3f(dot(x, u), dot(y, u), dot(y, v)));
}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let i = id.x;
    let j = 6*i;
    if (j >= arrayLength(&a)) { return; }
    let a0 = vec3f(a[j], a[j+1], a[j+2]);
    let a1 = vec3f(a[j+3], a[j+4], a[j+5]);
    ${code === 0 ? "" : `
    let b0 = vec3f(b[j], b[j+1], b[j+2]);
    let b1 = vec3f(b[j+3], b[j+4], b[j+5]);`}
    ${products[code]}
}`;
}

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
        pipelines = await Promise.all(products.map((_, op) => device.createComputePipelineAsync({
            layout: "auto", compute: { module: device.createShaderModule({ code: shader(op) }), entryPoint: "main" },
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
