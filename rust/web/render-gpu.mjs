// Drivers that draw a display scene of render.mjs with WebGPU or WebGL2. Both run the shaders of
// rust/gpu/shaders/render.wgsl. The WebGL2 driver uses the GLSL that is derived from it.
//
// The scene packs all buffers and names the pipelines. A driver only uploads data and records
// the passes, as rust/gpu/src/render.rs does for native programs.
import { shader } from "./render-shader.mjs";
import { glsl } from "./render-glsl.mjs";

const MATERIAL_BYTES = 128; // The shader reads the first half of a material record.
const DRAW = 6; // Numbers of one draw: pipeline, material, first index, indices, first instance, instances.
const align = (n, k) => Math.ceil(n / k) * k;

/**
 * Create a renderer for one scene.
 *
 * CANVAS is a canvas element, an OffscreenCanvas or undefined for images without a window.
 * BACKEND is "webgpu", "webgl2" or "auto", which uses WebGL2 where WebGPU is not available.
 * SAMPLES is 1, as in Chrono, or 4. Without a canvas, SRGB = false returns linear values.
 */
export async function createRenderer(scene, { canvas, backend = "auto", samples = 1, srgb = true, device } = {}) {
    if (![1, 4].includes(samples) || (canvas && !srgb) || !["auto", "webgpu", "webgl2"].includes(backend))
        throw new RangeError("invalid renderer options");
    let driver;
    if (backend !== "webgl2") {
        try {
            driver = await webgpu(scene.layout, { canvas, samples, srgb, device });
        } catch (error) {
            // A canvas that already has a WebGPU context cannot change to WebGL2.
            if (backend === "webgpu" || device || error.context) throw error;
        }
    }
    driver ??= webgl2(scene.layout, { canvas, samples, srgb });

    const { viewFloats } = scene.layout;
    let vertices = 0, indices = 0, textures = 0, all = true;
    // A lost context ignores all commands, so an image would stay blank without an error.
    let gone, disposed = false;
    const lost = new Promise(resolve => driver.lost.then(message => {
        if (!disposed) resolve(gone = message);
    }));

    return {
        backend: driver.name,
        adapter: driver.adapter,
        /** A promise of a message when the GPU context is lost. Create a new renderer on a new canvas then. Not after `dispose`. */
        lost,
        /**
         * Draw one image. SETTINGS are those of scene.pack. With READ the result is a promise of
         * { width, height, data } with RGBA8 pixels, the top row first. Throws after `lost`.
         */
        render(settings, { read = false } = {}) {
            if (gone) throw new Error(`the GPU context is lost: ${gone}`);
            const { width, height } = settings;
            const clear = scene.pack(settings);
            // A view of the packed data is valid until the next call of the scene, so upload it at once.
            const changed = scene.changes();
            const data = scene.buffer(6, Float32Array);
            if (driver.reserve("vertices", data.byteLength) || all) driver.write("vertices", 0, data);
            else if (changed) driver.write("vertices", 4 * changed[0], data.subarray(...changed));
            vertices = data.length;
            const index = scene.buffer(7, Uint32Array);
            if (driver.reserve("indices", index.byteLength) || all) indices = 0;
            if (index.length > indices) driver.write("indices", 4 * indices, index.subarray(indices));
            indices = index.length;
            all = false;
            const instances = scene.buffer(2, Float32Array);
            driver.reserve("instances", instances.byteLength);
            driver.write("instances", 0, instances);
            const materials = scene.buffer(5, Float32Array);
            driver.reserve("materials", materials.byteLength);
            driver.write("materials", 0, materials);
            const maps = scene.buffer(9, Uint32Array).slice();
            for (; scene.textureLevel(textures, 0); textures++) {
                const levels = [];
                const { levels: count, srgb } = scene.textureLevel(textures, 0);
                for (let i = 0; i < count; i++) {
                    const level = scene.textureLevel(textures, i);
                    levels.push({ ...level, data: level.data.slice() });
                }
                driver.texture(levels, srgb);
            }
            // One buffer holds the view and the shadow views at aligned offsets.
            const stride = align(4 * viewFloats, 256) / 4;
            const shadows = scene.buffer(1, Float32Array).slice();
            const cascades = shadows.length / viewFloats;
            const views = new Float32Array((1 + cascades) * stride);
            views.set(scene.buffer(0, Float32Array));
            for (let i = 0; i < cascades; i++)
                views.set(shadows.subarray(i * viewFloats, (i + 1) * viewFloats), (i + 1) * stride);
            driver.reserve("views", views.byteLength);
            driver.write("views", 0, views);
            const draws = scene.buffer(3, Uint32Array).slice();
            const shadowDraws = scene.buffer(4, Uint32Array).slice();
            const size = settings.shadowMaps?.size ?? 2048;
            return driver.draw({ width, height, clear, draws, shadowDraws, maps, cascades, size, viewStride: 4 * stride, read });
        },
        /** Release all GPU resources. */
        dispose() {
            disposed = true;
            driver.dispose();
        },
    };
}

async function webgpu(layout, { canvas, samples, srgb, device }) {
    if (!globalThis.navigator?.gpu) throw new Error("WebGPU is not available");
    const own = !device;
    let adapter = "";
    if (own) {
        const found = await navigator.gpu.requestAdapter();
        if (!found) throw new Error("no WebGPU adapter");
        const { vendor = "", architecture = "", description = "" } = found.info ?? {};
        adapter = [vendor, architecture, description].filter(Boolean).join(" ");
        device = await found.requestDevice();
    }
    const base = canvas ? navigator.gpu.getPreferredCanvasFormat() : "rgba8unorm";
    const format = srgb ? `${base}-srgb` : base;
    const depthFormat = "depth32float";
    let context;
    if (canvas) {
        context = canvas.getContext("webgpu");
        if (!context) throw Object.assign(new Error("the canvas has another context"), { context: true });
        const usage = GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.COPY_SRC;
        context.configure({ device, format: base, viewFormats: [format], usage, alphaMode: "opaque" });
    }
    device.pushErrorScope("validation");
    const module = device.createShaderModule({ code: shader });
    const both = GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT, fragment = GPUShaderStage.FRAGMENT;
    const uniform = size => ({ type: "uniform", hasDynamicOffset: true, minBindingSize: size });
    const viewBytes = 4 * layout.viewFloats;
    const viewEntry = { binding: 0, visibility: both, buffer: uniform(viewBytes) };
    const viewLayout = device.createBindGroupLayout({ entries: [
        viewEntry, { binding: 1, visibility: fragment, texture: { sampleType: "depth", viewDimension: "2d-array" } },
        { binding: 2, visibility: fragment, sampler: { type: "comparison" } },
    ] });
    const shadowLayout = device.createBindGroupLayout({ entries: [viewEntry] });
    const materialLayout = device.createBindGroupLayout({ entries: [
        { binding: 0, visibility: both, buffer: uniform(MATERIAL_BYTES) }, { binding: 1, visibility: fragment, sampler: {} },
        ...Array.from({ length: layout.maps }, (_, i) => ({ binding: 2 + i, visibility: fragment, texture: {} })),
    ] });
    const vertexFloats = layout.attributes.reduce((n, [, size]) => n + size, 0);
    const buffers = [
        { arrayStride: 4 * vertexFloats, attributes: layout.attributes.map(([offset, size], i) =>
            ({ format: `float32x${size}`, offset: 4 * offset, shaderLocation: i })) },
        { arrayStride: 4 * layout.instanceFloats, stepMode: "instance", attributes: [0, 1, 2, 3].map(i =>
            ({ format: "float32x4", offset: 16 * i, shaderLocation: 4 + i })) },
    ];
    const alpha = {
        color: { srcFactor: "src-alpha", dstFactor: "one-minus-src-alpha" }, alpha: { srcFactor: "one", dstFactor: "one-minus-src-alpha" },
    };
    const color = device.createPipelineLayout({ bindGroupLayouts: [viewLayout, materialLayout] });
    const depthOnly = device.createPipelineLayout({ bindGroupLayouts: [shadowLayout] });
    const pipelines = await Promise.all(layout.pipelines.map(p => device.createRenderPipelineAsync({
        layout: p.fragment ? color : depthOnly,
        vertex: { module, entryPoint: p.vertex, buffers },
        primitive: { cullMode: p.cullBack ? "back" : "none" },
        depthStencil: { format: depthFormat, depthWriteEnabled: p.depthWrite, depthCompare: p.compare },
        ...p.fragment && {
            multisample: { count: samples },
            fragment: { module, entryPoint: p.fragment, targets: [{ format, ...p.blend && { blend: alpha } }] },
        },
    })));
    const linear = { magFilter: "linear", minFilter: "linear" };
    const sampler = device.createSampler({ ...linear, mipmapFilter: "linear", addressModeU: "repeat", addressModeV: "repeat" });
    const comparison = device.createSampler({ ...linear, compare: "greater" });
    const invalid = await device.popErrorScope();
    if (invalid) throw new Error(invalid.message);

    const store = {};
    const usages = {
        vertices: GPUBufferUsage.VERTEX, instances: GPUBufferUsage.VERTEX, indices: GPUBufferUsage.INDEX,
        views: GPUBufferUsage.UNIFORM, materials: GPUBufferUsage.UNIFORM,
    };
    const textures = [];
    let groups = new Map(), target, shadowMaps;
    function upload(levels, srgb) {
        const [{ width, height }] = levels;
        const texture = device.createTexture({
            size: [width, height], mipLevelCount: levels.length, format: srgb ? "rgba8unorm-srgb" : "rgba8unorm",
            usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST,
        });
        levels.forEach((l, mipLevel) => device.queue.writeTexture({ texture, mipLevel }, l.data, { bytesPerRow: 4 * l.width }, [l.width, l.height]));
        return texture;
    }
    const white = upload([{ width: 1, height: 1, data: new Uint8Array(4).fill(255) }], false);

    function materialGroup(ids) {
        const key = ids.join();
        if (!groups.has(key)) groups.set(key, device.createBindGroup({ layout: materialLayout, entries: [
            { binding: 0, resource: { buffer: store.materials, size: MATERIAL_BYTES } }, { binding: 1, resource: sampler },
            ...Array.from(ids, (id, i) => ({ binding: 2 + i, resource: (textures[id] ?? white).createView() })),
        ] }));
        return groups.get(key);
    }
    function prepare(width, height) {
        if (target?.width === width && target.height === height) return;
        for (const t of [target?.color, target?.wide, target?.depth]) t?.destroy();
        const create = (format, sampleCount, usage = 0) =>
            device.createTexture({ size: [width, height], sampleCount, format, usage: usage | GPUTextureUsage.RENDER_ATTACHMENT });
        target = {
            width, height, depth: create(depthFormat, samples),
            wide: samples > 1 ? create(format, samples) : undefined,
            color: context ? undefined : create(format, 1, GPUTextureUsage.COPY_SRC),
        };
        if (canvas && (canvas.width !== width || canvas.height !== height)) Object.assign(canvas, { width, height });
    }
    function prepareShadows(size, layers) {
        if (shadowMaps?.size === size && shadowMaps.layers === layers && shadowMaps.views === store.views) return;
        shadowMaps?.texture.destroy();
        const texture = device.createTexture({
            size: [size, size, layers], format: depthFormat, usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING,
        });
        const entry = { binding: 0, resource: { buffer: store.views, size: viewBytes } };
        shadowMaps = {
            size, layers, texture, views: store.views, each: device.createBindGroup({ layout: shadowLayout, entries: [entry] }),
            group: device.createBindGroup({ layout: viewLayout, entries: [
                entry, { binding: 1, resource: texture.createView({ dimension: "2d-array" }) }, { binding: 2, resource: comparison },
            ] }),
        };
    }
    function record(pass, draws, maps) {
        if (!draws.length) return;
        pass.setVertexBuffer(0, store.vertices);
        pass.setVertexBuffer(1, store.instances);
        pass.setIndexBuffer(store.indices, "uint32");
        for (let i = 0; i < draws.length; i += DRAW) {
            const [pipeline, material, first, count, instance, instances] = draws.subarray(i, i + DRAW);
            pass.setPipeline(pipelines[pipeline]);
            if (layout.pipelines[pipeline].fragment) {
                const ids = maps.subarray(material * layout.maps, (material + 1) * layout.maps);
                pass.setBindGroup(1, materialGroup(ids), [4 * layout.materialFloats * material]);
            }
            pass.drawIndexed(count, instances, first, 0, instance);
        }
    }
    return {
        name: "webgpu",
        adapter,
        lost: device.lost.then(({ message, reason }) => message || reason),
        reserve(name, size) {
            if (store[name]?.size >= size) return false;
            const old = store[name];
            const capacity = Math.min(Math.max(256, 2 ** Math.ceil(Math.log2(size || 1))), device.limits.maxBufferSize);
            if (capacity < size) throw new RangeError("the scene is too large for WebGPU");
            store[name] = device.createBuffer({ size: capacity, usage: usages[name] | GPUBufferUsage.COPY_DST });
            old?.destroy();
            if (name === "materials") groups = new Map();
            return true;
        },
        write(name, offset, data) {
            if (data.length) device.queue.writeBuffer(store[name], offset, data);
        },
        texture(levels, srgb) { textures.push(upload(levels, srgb)); },
        draw({ width, height, clear, draws, shadowDraws, maps, cascades, size, viewStride, read }) {
            prepare(width, height);
            prepareShadows(cascades ? size : 1, cascades || 1);
            const encoder = device.createCommandEncoder();
            const depth = (view, depthClearValue) => ({ view, depthClearValue, depthLoadOp: "clear", depthStoreOp: "store" });
            for (let i = 0; i < cascades; i++) {
                const view = shadowMaps.texture.createView({ dimension: "2d", baseArrayLayer: i, arrayLayerCount: 1 });
                const pass = encoder.beginRenderPass({ colorAttachments: [], depthStencilAttachment: depth(view, 1) });
                pass.setBindGroup(0, shadowMaps.each, [viewStride * (1 + i)]);
                record(pass, shadowDraws, maps);
                pass.end();
            }
            const image = context ? context.getCurrentTexture() : target.color;
            const view = image.createView({ format });
            const pass = encoder.beginRenderPass({
                colorAttachments: [{
                    view: target.wide?.createView() ?? view, ...target.wide && { resolveTarget: view },
                    clearValue: clear, loadOp: "clear", storeOp: "store",
                }],
                depthStencilAttachment: depth(target.depth.createView(), 0),
            });
            pass.setBindGroup(0, shadowMaps.group, [0]);
            record(pass, draws, maps);
            pass.end();
            const bytesPerRow = align(4 * width, 256);
            const copy = read && device.createBuffer({ size: bytesPerRow * height, usage: GPUBufferUsage.MAP_READ | GPUBufferUsage.COPY_DST });
            if (read) encoder.copyTextureToBuffer({ texture: image }, { buffer: copy, bytesPerRow }, [width, height]);
            device.queue.submit([encoder.finish()]);
            if (!read) return undefined;
            return copy.mapAsync(GPUMapMode.READ).then(() => {
                const rows = new Uint8Array(copy.getMappedRange());
                const data = new Uint8ClampedArray(4 * width * height);
                for (let y = 0; y < height; y++) data.set(rows.subarray(y * bytesPerRow, y * bytesPerRow + 4 * width), 4 * width * y);
                copy.destroy();
                if (base.startsWith("bgra")) for (let i = 0; i < data.length; i += 4) [data[i], data[i + 2]] = [data[i + 2], data[i]];
                return { width, height, data };
            });
        },
        dispose() {
            for (const b of Object.values(store)) b.destroy();
            for (const t of [...textures, white, target?.color, target?.wide, target?.depth, shadowMaps?.texture]) t?.destroy();
            context?.unconfigure();
            if (own) device.destroy();
        },
    };
}

function webgl2(layout, { canvas, samples, srgb }) {
    const surface = canvas ?? new OffscreenCanvas(1, 1);
    const gl = surface.getContext("webgl2", { alpha: false, antialias: false, depth: false, stencil: false });
    if (!gl) throw new Error("This browser has neither WebGPU nor WebGL2. Enable hardware acceleration.");
    const info = gl.getExtension("WEBGL_debug_renderer_info");
    const programs = new Map();
    function program(vertex, fragment) {
        const key = `${vertex} ${fragment}`;
        if (programs.has(key)) return programs.get(key);
        const p = gl.createProgram();
        const stages = fragment ? [vertex, fragment] : [vertex];
        const attach = (type, source) => {
            const s = gl.createShader(type);
            gl.shaderSource(s, source);
            gl.compileShader(s);
            if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(`${key}: ${gl.getShaderInfoLog(s)}`);
            gl.attachShader(p, s);
            gl.deleteShader(s);
        };
        attach(gl.VERTEX_SHADER, glsl[vertex].source);
        // WebGL2 needs a fragment shader also for a depth pass.
        attach(gl.FRAGMENT_SHADER, fragment ? glsl[fragment].source : "#version 300 es\nvoid main() {}\n");
        gl.linkProgram(p);
        if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(`${key}: ${gl.getProgramInfoLog(p)}`);
        gl.useProgram(p);
        for (const { blocks, samplers } of stages.map(name => glsl[name])) {
            // The group is the index of a uniform buffer, the binding is the texture unit.
            for (const [name, [group]] of Object.entries(blocks)) gl.uniformBlockBinding(p, gl.getUniformBlockIndex(p, name), group);
            for (const [name, [, binding]] of Object.entries(samplers)) gl.uniform1i(gl.getUniformLocation(p, name), binding);
        }
        programs.set(key, p);
        return p;
    }
    const pipelines = layout.pipelines.map(p => ({ ...p, program: program(p.vertex, p.fragment) }));
    const copy = program("vs_copy", "fs_copy");

    const store = {}, sizes = {};
    const binds = {
        vertices: gl.ARRAY_BUFFER, instances: gl.ARRAY_BUFFER, indices: gl.ELEMENT_ARRAY_BUFFER, views: gl.UNIFORM_BUFFER, materials: gl.UNIFORM_BUFFER,
    };
    const vertexFloats = layout.attributes.reduce((n, [, size]) => n + size, 0);
    const array = gl.createVertexArray(), empty = gl.createVertexArray();
    const textures = [];
    let target, shadowMaps;
    function upload(levels, srgb) {
        const [{ width, height }] = levels;
        const texture = gl.createTexture();
        gl.activeTexture(gl.TEXTURE15);
        gl.bindTexture(gl.TEXTURE_2D, texture);
        gl.texStorage2D(gl.TEXTURE_2D, levels.length, srgb ? gl.SRGB8_ALPHA8 : gl.RGBA8, width, height);
        levels.forEach((l, i) => gl.texSubImage2D(gl.TEXTURE_2D, i, 0, 0, l.width, l.height, gl.RGBA, gl.UNSIGNED_BYTE, l.data));
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
        return texture;
    }
    const white = upload([{ width: 1, height: 1, data: new Uint8Array(4).fill(255) }], false);

    function check(what) {
        const status = gl.checkFramebufferStatus(gl.FRAMEBUFFER);
        if (status !== gl.FRAMEBUFFER_COMPLETE) throw new Error(`WebGL2 ${what}: status ${status}`);
    }
    function prepare(width, height) {
        if (target?.width === width && target.height === height) return;
        if (target) {
            gl.deleteTexture(target.color);
            for (const b of target.buffers) gl.deleteRenderbuffer(b);
            for (const f of [target.frame, target.wide]) if (f) gl.deleteFramebuffer(f);
        }
        const format = srgb ? gl.SRGB8_ALPHA8 : gl.RGBA8;
        const color = gl.createTexture(), buffers = [];
        gl.activeTexture(gl.TEXTURE15);
        gl.bindTexture(gl.TEXTURE_2D, color);
        gl.texStorage2D(gl.TEXTURE_2D, 1, format, width, height);
        for (const f of [gl.TEXTURE_MIN_FILTER, gl.TEXTURE_MAG_FILTER]) gl.texParameteri(gl.TEXTURE_2D, f, gl.NEAREST);
        const renderbuffer = (attachment, format) => {
            const b = gl.createRenderbuffer();
            gl.bindRenderbuffer(gl.RENDERBUFFER, b);
            gl.renderbufferStorageMultisample(gl.RENDERBUFFER, samples > 1 ? samples : 0, format, width, height);
            gl.framebufferRenderbuffer(gl.FRAMEBUFFER, attachment, gl.RENDERBUFFER, b);
            buffers.push(b);
        };
        const frame = gl.createFramebuffer();
        let wide;
        if (samples > 1) {
            gl.bindFramebuffer(gl.FRAMEBUFFER, wide = gl.createFramebuffer());
            renderbuffer(gl.COLOR_ATTACHMENT0, format);
            renderbuffer(gl.DEPTH_ATTACHMENT, gl.DEPTH_COMPONENT32F);
            check("multisampled target");
        }
        gl.bindFramebuffer(gl.FRAMEBUFFER, frame);
        gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, color, 0);
        if (!wide) renderbuffer(gl.DEPTH_ATTACHMENT, gl.DEPTH_COMPONENT32F);
        check("target");
        target = { width, height, color, buffers, frame, wide };
        if (canvas && (canvas.width !== width || canvas.height !== height)) Object.assign(canvas, { width, height });
    }
    function prepareShadows(size, layers) {
        if (shadowMaps?.size === size && shadowMaps.layers === layers) return;
        if (shadowMaps) {
            gl.deleteTexture(shadowMaps.texture);
            gl.deleteFramebuffer(shadowMaps.frame);
        }
        const texture = gl.createTexture();
        gl.activeTexture(gl.TEXTURE1);
        gl.bindTexture(gl.TEXTURE_2D_ARRAY, texture);
        gl.texStorage3D(gl.TEXTURE_2D_ARRAY, 1, gl.DEPTH_COMPONENT32F, size, size, layers);
        for (const [name, value] of [
            [gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR], [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE],
            [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE], [gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE], [gl.TEXTURE_COMPARE_FUNC, gl.GREATER],
        ]) gl.texParameteri(gl.TEXTURE_2D_ARRAY, name, value);
        shadowMaps = { size, layers, texture, frame: gl.createFramebuffer() };
    }
    const compare = { "less": gl.LESS, "greater": gl.GREATER, "greater-equal": gl.GEQUAL, "always": gl.ALWAYS };
    function record(draws, maps) {
        gl.bindVertexArray(array);
        gl.enable(gl.DEPTH_TEST);
        // The derived vertex shaders reverse Y, which reverses the winding of the triangles.
        gl.frontFace(gl.CW);
        gl.bindBuffer(gl.ARRAY_BUFFER, store.vertices);
        layout.attributes.forEach(([offset, size], i) => {
            gl.enableVertexAttribArray(i);
            gl.vertexAttribPointer(i, size, gl.FLOAT, false, 4 * vertexFloats, 4 * offset);
        });
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, store.indices);
        gl.bindBuffer(gl.ARRAY_BUFFER, store.instances);
        for (let i = 0; i < draws.length; i += DRAW) {
            const [id, material, first, count, instance, instances] = draws.subarray(i, i + DRAW);
            const p = pipelines[id];
            gl.useProgram(p.program);
            gl.depthFunc(compare[p.compare]);
            gl.depthMask(p.depthWrite);
            (p.cullBack ? gl.enable : gl.disable).call(gl, gl.CULL_FACE);
            (p.blend ? gl.enable : gl.disable).call(gl, gl.BLEND);
            gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
            if (p.fragment) {
                gl.bindBufferRange(gl.UNIFORM_BUFFER, 1, store.materials, 4 * layout.materialFloats * material, MATERIAL_BYTES);
                for (let k = 0; k < layout.maps; k++) {
                    gl.activeTexture(gl.TEXTURE2 + k);
                    gl.bindTexture(gl.TEXTURE_2D, textures[maps[material * layout.maps + k]] ?? white);
                }
            }
            // WebGL2 has no first instance, so move the start of the instance attributes.
            for (let k = 0; k < 4; k++) {
                gl.enableVertexAttribArray(4 + k);
                gl.vertexAttribPointer(4 + k, 4, gl.FLOAT, false, 4 * layout.instanceFloats, 4 * layout.instanceFloats * instance + 16 * k);
                gl.vertexAttribDivisor(4 + k, 1);
            }
            gl.drawElementsInstanced(gl.TRIANGLES, count, gl.UNSIGNED_INT, 4 * first, instances);
        }
    }
    function clearDepth(value) {
        gl.depthMask(true);
        gl.clearBufferfv(gl.DEPTH, 0, [value]);
    }
    return {
        name: "webgl2",
        adapter: gl.getParameter(info ? info.UNMASKED_RENDERER_WEBGL : gl.RENDERER),
        lost: new Promise(resolve => surface.addEventListener("webglcontextlost",
            event => resolve(event.statusMessage || "WebGL context lost"), { once: true })),
        reserve(name, size) {
            if (sizes[name] >= size) return false;
            if (store[name]) gl.deleteBuffer(store[name]);
            store[name] = gl.createBuffer();
            sizes[name] = Math.max(256, 2 ** Math.ceil(Math.log2(size || 1)));
            // The binding of an index buffer belongs to the vertex array.
            gl.bindVertexArray(array);
            gl.bindBuffer(binds[name], store[name]);
            gl.bufferData(binds[name], sizes[name], gl.DYNAMIC_DRAW);
            return true;
        },
        write(name, offset, data) {
            if (!data.length) return;
            gl.bindVertexArray(array);
            gl.bindBuffer(binds[name], store[name]);
            gl.bufferSubData(binds[name], offset, data);
        },
        texture(levels, srgb) { textures.push(upload(levels, srgb)); },
        draw({ width, height, clear, draws, shadowDraws, maps, cascades, size, viewStride, read }) {
            prepare(width, height);
            prepareShadows(cascades ? size : 1, cascades || 1);
            const viewBytes = 4 * layout.viewFloats;
            // Do not sample the shadow maps while they are the target.
            gl.activeTexture(gl.TEXTURE1);
            gl.bindTexture(gl.TEXTURE_2D_ARRAY, null);
            for (let i = 0; i < cascades; i++) {
                gl.bindFramebuffer(gl.FRAMEBUFFER, shadowMaps.frame);
                gl.framebufferTextureLayer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, shadowMaps.texture, 0, i);
                gl.drawBuffers([gl.NONE]);
                gl.viewport(0, 0, size, size);
                clearDepth(1);
                gl.bindBufferRange(gl.UNIFORM_BUFFER, 0, store.views, viewStride * (1 + i), viewBytes);
                record(shadowDraws, maps);
            }
            gl.activeTexture(gl.TEXTURE1);
            gl.bindTexture(gl.TEXTURE_2D_ARRAY, shadowMaps.texture);
            gl.bindFramebuffer(gl.FRAMEBUFFER, target.wide ?? target.frame);
            gl.viewport(0, 0, width, height);
            gl.clearBufferfv(gl.COLOR, 0, clear);
            clearDepth(0);
            gl.bindBufferRange(gl.UNIFORM_BUFFER, 0, store.views, 0, viewBytes);
            record(draws, maps);
            if (target.wide) {
                gl.bindFramebuffer(gl.READ_FRAMEBUFFER, target.wide);
                gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, target.frame);
                gl.blitFramebuffer(0, 0, width, height, 0, 0, width, height, gl.COLOR_BUFFER_BIT, gl.NEAREST);
            }
            if (canvas) {
                gl.bindFramebuffer(gl.FRAMEBUFFER, null);
                gl.disable(gl.DEPTH_TEST);
                gl.disable(gl.CULL_FACE);
                gl.disable(gl.BLEND);
                gl.useProgram(copy);
                gl.activeTexture(gl.TEXTURE2);
                gl.bindTexture(gl.TEXTURE_2D, target.color);
                gl.bindVertexArray(empty);
                gl.drawArrays(gl.TRIANGLES, 0, 3);
                gl.bindTexture(gl.TEXTURE_2D, white);
            }
            const error = gl.getError();
            if (error) throw new Error(`WebGL2 error ${error}`);
            if (!read) return undefined;
            const data = new Uint8Array(4 * width * height);
            gl.bindFramebuffer(gl.FRAMEBUFFER, target.frame);
            gl.readPixels(0, 0, width, height, gl.RGBA, gl.UNSIGNED_BYTE, data);
            return Promise.resolve({ width, height, data: new Uint8ClampedArray(data.buffer) });
        },
        dispose: () => gl.getExtension("WEBGL_lose_context")?.loseContext(),
    };
}
