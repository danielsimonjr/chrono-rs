// Display scenes for run-time visualization, after chrono_vsg and chrono_irrlicht.
//
// createRenderScene holds the scene in WebAssembly and packs its GPU buffers there.

const NONE = 0xffffffff;
const SHAPES = ["box", "die", "sphere", "ellipsoid", "cylinder", "capsule", "cone", "roundedBox", "roundedCylinder", "barrel"];
const SHADING = ["physical", "specularGlossiness", "phong", "unlit"];
const MAPS = ["base", "normal", "occlusion", "emissive", "specular", "metalRough", "opacity"];
const LIGHTS = ["ambient", "directional", "point", "spot"];

function check(ok) {
    if (!ok) throw new RangeError("invalid display input");
}

async function instantiate(source) {
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    return (await WebAssembly.instantiate(module)).exports;
}

/**
 * Create an empty scene. SOURCE holds the bytes of chrono_rs.wasm or a compiled module.
 *
 * Lengths are in m, angles of the sun in rad. Poses are { position, rotation } with a unit
 * quaternion [w, x, y, z]. Colors are sRGB values between 0 and 1.
 */
export async function createRenderScene(source) {
    const wasm = await instantiate(source);
    wasm.render_new();

    function write(...parts) {
        const length = parts.reduce((n, p) => n + p.length, 0);
        const pointer = wasm.mesh_values(length) >>> 0;
        check(length === 0 || pointer);
        const out = new Float64Array(wasm.memory.buffer, pointer, length);
        let k = 0;
        for (const p of parts) { out.set(p, k); k += p.length; }
    }
    const read = count => new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, count).slice();
    const id = value => { check(value >>> 0 !== NONE); return value >>> 0; };
    const vector = v => { check(v?.length === 3); return v; };
    const poseOf = ({ position = [0, 0, 0], rotation = [1, 0, 0, 0] } = {}) => {
        check(position.length === 3 && rotation.length === 4);
        return [...position, ...rotation];
    };

    /** View of a packed buffer. It is valid until the next call of the scene. */
    function buffer(kind, Type) {
        const pointer = wasm.render_buffer(kind) >>> 0;
        return new Type(wasm.memory.buffer, pointer, read(1)[0]);
    }
    const bytes = () => buffer(8, Uint8Array);
    wasm.render_layout();
    const layout = JSON.parse(new TextDecoder().decode(bytes()));

    function material(target, {
        shading = "physical", diffuse = [1, 1, 1], specular = [.2, .2, .2], emissive = [0, 0, 0], ambient = [1, 1, 1],
        opacity = 1, shininess = 88, metallic = 0, roughness = 0, cutoff = 0, textureScale = [1, 1], brightness = 1,
        lineWidth = 1, lineOffset = 0, maps = {},
    } = {}) {
        check(Object.keys(maps).every(name => MAPS.includes(name)) && textureScale.length === 2);
        write([SHADING.indexOf(shading)], vector(diffuse), vector(specular), vector(emissive), vector(ambient),
            [opacity, shininess, metallic, roughness, cutoff, ...textureScale, brightness, lineWidth, lineOffset, 0, 0, 0],
            MAPS.map(name => maps[name] ?? -1));
        return id(wasm.render_material(target));
    }

    const flags = new Map();
    function setObject(object, { pose, scale, color, material = NONE, ...change } = {}) {
        const old = flags.get(object);
        check(old);
        const next = { ...old, ...change };
        check(Object.keys(next).length === 4);
        const { visible, doubleSided, overlay, shadow } = next;
        write(pose ? poseOf(pose) : Array(7).fill(NaN), scale ? vector(scale) : [NaN, NaN, NaN], color ? vector(color) : [NaN, NaN, NaN]);
        check(wasm.render_set_object(object, material, visible | doubleSided << 1 | overlay << 2 | shadow << 3));
        flags.set(object, next);
    }
    function register(object, options) {
        flags.set(object, { visible: true, doubleSided: false, overlay: false, shadow: true });
        setObject(object, options);
        return object;
    }

    const cameraOf = ({ eye = [-10, 0, 0], target = [0, 0, 0], up = [0, 0, 1], fov = 40, height, near = .05, far = 500 } = {}) =>
        [...vector(eye), ...vector(target), ...vector(up), ...(height === undefined ? [0, fov] : [1, height]), near, far];

    function lightOf({ type, color = [1, 1, 1], intensity = 1, position, direction, inner = 0, outer = .5, shadows = false }) {
        const kind = LIGHTS.indexOf(type);
        const place = kind === 1 ? direction : position;
        return [kind, ...vector(color), intensity, ...(kind ? vector(place) : [0, 0, 0]), ...(kind === 3 ? vector(direction) : [0, 0, 0]),
            ...(kind === 3 ? [inner, outer] : [Number(shadows), 0]), 0];
    }

    return {
        layout,
        buffer,
        /** Values of a texture level for upload. */
        textureLevel(texture, level = 0) {
            if (!wasm.render_texture_level(texture, level)) return undefined;
            const [width, height, levels, srgb] = read(4);
            return { width, height, levels, srgb: !!srgb, data: bytes() };
        },
        /** The changed range of vertex values, once. */
        changes() {
            return wasm.render_changes() ? read(2) : undefined;
        },
        material: options => material(NONE, options),
        setMaterial(target, options) { material(target, options); },
        /** Add RGBA8 pixels, the top row first. Color images are sRGB, other maps are linear. */
        texture({ width, height, data, srgb = true }) {
            const pointer = wasm.render_bytes(data.length) >>> 0;
            check(pointer);
            new Uint8Array(wasm.memory.buffer, pointer, data.length).set(data);
            return id(wasm.render_texture(width, height, srgb));
        },
        /**
         * Add a primitive shape. Sizes: box, die and ellipsoid [x, y, z]; sphere [radius]; cylinder,
         * capsule and cone [radius, height]; roundedBox [x, y, z, radius]; roundedCylinder [radius,
         * height, rim]; barrel [low, high, vertical, horizontal, offset]. OPTIONS holds the pose, the
         * color factor and the flags visible, doubleSided, overlay and shadow.
         */
        shape(type, sizes, material, options) {
            const kind = SHAPES.indexOf(type);
            check(kind >= 0 && sizes.length <= 5);
            write(sizes, Array(5 - sizes.length).fill(0));
            return register(id(wasm.render_shape(kind, material)), options);
        },
        /** Add triangles with a normal for each vertex. COLORS holds RGBA. */
        mesh({ positions, normals, uv, colors, indices, sky = false }) {
            const n = positions.length / 3;
            check(Number.isInteger(n) && normals.length === 3 * n && (!uv || uv.length === 2 * n) && (!colors || colors.length === 4 * n));
            write(positions, normals, uv ?? new Float64Array(2 * n), colors ?? [], indices);
            return id(wasm.render_mesh(n, !!colors, sky));
        },
        /** Add segments. Each has 12 numbers: two points and two colors. */
        lines(segments) {
            write(segments);
            return id(wasm.render_lines());
        },
        billboard: () => id(wasm.render_billboard()),
        wireframe: mesh => id(wasm.render_wireframe(mesh)),
        /** Replace the vertices of a mesh, with the same number of vertices. */
        updateMesh(mesh, { positions, normals, colors }) {
            write(positions, normals, colors ?? []);
            check(wasm.render_update(mesh, false));
        },
        updateLines(mesh, segments) {
            write(segments);
            check(wasm.render_update(mesh, true));
        },
        object: (mesh, material, options) => register(id(wasm.render_object(mesh, material)), options),
        setObject,
        /** Set many poses in one call. ROWS holds [object, position, quaternion], 8 numbers each. */
        setPoses(rows) {
            write(rows);
            check(wasm.render_poses());
        },
        /** Draw an object once for each particle { pose, color, visible }. */
        setParticles(object, particles) {
            write(particles.flatMap(({ pose, color = [1, 1, 1], visible = true }) => [...poseOf(pose), ...vector(color), Number(visible)]));
            check(wasm.render_particles(object));
        },
        /** Pack one image and return its clear color. */
        pack({ width, height, input, camera, background = [.1, .2, .3], sun = {}, shadowMaps = {}, lights = [], decode = true }) {
            const { intensity = 1, azimuth = .75 * Math.PI, elevation = .25 * Math.PI, yUp = false, shadows = false } = sun || {};
            const { cascades = 4, size = 2048, bias = .002, distance = 500 } = shadowMaps;
            if (input) write(input);
            else write(cameraOf(camera), vector(background), [intensity, azimuth, elevation, yUp, shadows].map(Number),
                [cascades, size, bias, distance, Number(decode), Number(!!sun)], lights.flatMap(lightOf));
            check(wasm.render_pack(width, height));
            return Array.from(read(4));
        },
        /**
         * Replace the scene by an example of layout.gallery. The result is the settings for pack
         * and render.
         */
        gallery(name, width, height) {
            const count = wasm.render_gallery(layout.gallery.indexOf(name), width, height);
            check(count);
            flags.clear();
            return { width, height, input: read(count) };
        },
        /** Pixel position and distance along the view for each point. NaN marks a point behind the camera. */
        project(camera, points, width, height) {
            write(cameraOf(camera), points.flat());
            const out = read(wasm.render_project(width, height));
            check(out.length === 3 * points.length);
            return points.map((_, i) => Array.from(out.subarray(3 * i, 3 * i + 3)));
        },
        /** The ray through a pixel. */
        ray(camera, x, y, width, height) {
            write(cameraOf(camera), [x, y]);
            const out = Array.from(read(wasm.render_ray(width, height)));
            check(out.length === 6);
            return { origin: out.slice(0, 3), direction: out.slice(3) };
        },
        /** The nearest object on a ray, or undefined. */
        pick({ origin, direction }) {
            write(vector(origin), vector(direction));
            if (!wasm.render_pick()) return undefined;
            const [object, particle, distance] = read(3);
            return { object, particle, distance };
        },
        bounds() {
            if (!wasm.render_bounds()) return undefined;
            const b = Array.from(read(6));
            return { min: b.slice(0, 3), max: b.slice(3) };
        },
    };
}
