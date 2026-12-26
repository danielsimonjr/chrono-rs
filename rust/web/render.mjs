// Display scenes for run-time visualization, after chrono_vsg and chrono_irrlicht.
//
// createRenderScene holds the scene in WebAssembly and packs its GPU buffers there.

const NONE = 0xffffffff;
const SHAPES = ["box", "die", "sphere", "ellipsoid", "cylinder", "capsule", "cone", "roundedBox", "roundedCylinder", "barrel"];
const SHADING = ["physical", "specularGlossiness", "phong", "unlit"];
const MAPS = ["base", "normal", "occlusion", "emissive", "specular", "metalRough", "opacity"];
const FRAMES = ["world", "body", "com", "link1", "link2"];
const CONTACTS = ["normal", "distance", "normalForce", "force"];
const CONTACT_LABELS = ["distance", "force", "normalForce", "tangentForce", "torque", "spinTorque", "rollTorque"];
const LINK_LABELS = ["force", "forceX", "forceY", "forceZ", "torque", "torqueX", "torqueY", "torqueZ"];
const MODES = ["chase", "follow", "track", "inside", "free", "fixed"];
const KEYS = ["ArrowUp", "ArrowDown", "ArrowRight", "ArrowLeft", "PageUp", "PageDown"];
const VALUES = ["none", "surface", "contactSurfaces", "loadSurfaces",
    ...["displacement", "speed", "acceleration"].flatMap(name => ["", "X", "Y", "Z"].map(axis => name + axis)),
    "strainVonMises", "stressVonMises", "strainHydrostatic", "stressHydrostatic",
    "beamMx", "beamMy", "beamMz", "beamTx", "beamTy", "beamTz", "field", "cableAxial", "cableBending"];
const QUANTITIES = ["none", "displacement", "vonMises", "beamTx", "beamTy", "beamTz", "beamMx", "beamMy", "beamMz"];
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

    const flat = pose => poseOf(pose);
    const bodyRow = ({ pose, com = pose, fixed = false }) => [...flat(pose), ...flat(com), Number(fixed)];
    const linkRow = ({ frames, force = [0, 0, 0], torque = [0, 0, 0] }) => [...frames.flatMap(flat), ...vector(force), ...vector(torque)];
    const contactRow = ({ points, plane = [1, 0, 0, 0], distance = 0, force = [0, 0, 0], torque = [0, 0, 0] }) =>
        [...points.flat(), ...plane, distance, ...vector(force), ...vector(torque)];
    const string = length => { check(length); return new TextDecoder().decode(bytes()); };
    function look(count = 9) {
        const [a, b, c, d, e, f, g, h, i, mode] = read(count);
        return { eye: [a, b, c], target: [d, e, f], up: [g, h, i], ...mode !== undefined && { mode: MODES[mode] } };
    }
    function values(call, rows, name, names) {
        const mode = names.indexOf(name);
        check(mode >= 0);
        write(rows);
        check(call(mode));
        return Array.from(read(rows.length / (names === LINK_LABELS ? 20 : 17)));
    }
    function sectionRow({ radius, resolution: count = 10, size, lines = [] } = {}) {
        if (radius !== undefined) return [0, radius, count];
        return size ? [1, ...size] : [2, lines.length, ...lines.flatMap(l => [l.length, ...l.flat()])];
    }
    function elementRow({ type, nodes, values, section, frames, points, triangle, resolution }) {
        if (type === "tetrahedron") return [0, ...nodes, ...values ?? [NaN, 0, 0, 0]];
        if (type === "hexahedron") return [1, ...nodes];
        if (type === "beam") {
            return [2, ...sectionRow(section), frames.length, ...frames.flatMap((f, i) => [...flat(f), values?.[i] ?? 0])];
        }
        if (type === "shell") return [3, Number(triangle), resolution, ...points.flatMap((p, i) => [...vector(p), values?.[i] ?? 0])];
        check(type === "face");
        return [4, ...points.flat()];
    }

    return {
        layout,
        /**
         * A camera that follows a body, after ChChaseCamera. Its modes are chase, follow, track,
         * inside, free and fixed. zoom, turn and raise take 1 or -1. update moves the camera for a
         * time step and returns { eye, target, up, mode }.
         */
        chaseCamera({ body, target = [0, 0, 0], driver, distance = 5, height = 1, up = [0, 0, 1] } = {}) {
            write(flat(body), vector(target), flat(driver), [distance, height], vector(up));
            check(wasm.camera_chase());
            const control = operation => value => check(wasm.camera_chase_control(operation, value));
            return {
                zoom: control(0), turn: control(1), raise: control(2), angle: control(4),
                mode(name) { check(MODES.includes(name)); control(3)(MODES.indexOf(name)); },
                gains([horizontal, vertical]) { control(5)(horizontal); control(6)(vertical); },
                // ChChaseCamera::SetMultLimits: the range of the zoom factor, 0.5 to 10 by default.
                setMultLimits(min, max) { check(Number.isFinite(min) && Number.isFinite(max)); control(7)(min); control(8)(max); },
                fix(position, target) { write(vector(position), target ? vector(target) : []); check(wasm.camera_chase_fix()); },
                update(body, step) { write(flat(body)); check(wasm.camera_chase_update(step)); return look(10); },
            };
        },
        /**
         * A camera that the mouse and the keys move, after the Irrlicht camera of Chrono. pointer
         * takes fractions of the window. update applies the input of one image.
         */
        orbitCamera({ eye, target = [0, 0, 0], yUp = false, limits = [.6, 2000], rotateSpeed = -160, zoomSpeed = 1, moveSpeed = .003 }) {
            const set = (eye, target) => {
                write(vector(eye), vector(target), limits, [rotateSpeed, zoomSpeed, moveSpeed]);
                check(wasm.camera_orbit(yUp));
            };
            set(eye, target);
            const event = (kind, a, b = 0) => check(wasm.camera_orbit_event(kind, a, b));
            return {
                /** Start again from another position. */
                set,
                pointer: (x, y) => event(0, x, y),
                button: (button, down) => event(1, button, Number(down)),
                wheel: step => event(2, step),
                /** Set a key by its name in a KeyboardEvent. The result tells if the camera uses it. */
                key(name, down) { const k = KEYS.indexOf(name); if (k >= 0) event(3, k, Number(down)); return k >= 0; },
                rotate: degrees => event(4, degrees),
                update() { check(wasm.camera_orbit_update()); return look(); },
            };
        },
        /**
         * Show the state of a system. bodies: { pose, com, fixed }. links: { frames, force, torque }.
         * contacts: { points, plane, distance, force, torque }. OPTIONS: frames { world, body, com,
         * link1, link2 } with sizes in m, comSymbol, contacts (normal, distance, normalForce or
         * force), contactScale, linkLoad (force or torque) and linkScale. A size of zero hides.
         */
        symbols({ bodies = [], links = [], contacts = [] }, { frames = {}, comSymbol = 0, contacts: vectors, contactScale = 1, linkLoad = "force", linkScale = 0 } = {}) {
            const kind = vectors ? CONTACTS.indexOf(vectors) : -1;
            check((!vectors || kind >= 0) && Object.keys(frames).every(name => FRAMES.includes(name)) && ["force", "torque"].includes(linkLoad));
            write(FRAMES.map(name => frames[name] ?? 0), [comSymbol, kind, contactScale, Number(linkLoad === "torque"), linkScale],
                bodies.flatMap(bodyRow), links.flatMap(linkRow), contacts.flatMap(contactRow));
            check(wasm.render_symbols(bodies.length, links.length, contacts.length));
        },
        /** The value of a label for each contact or link. */
        contactValues: (contacts, name) => values(wasm.render_contact_values, contacts.flatMap(contactRow), name, CONTACT_LABELS),
        linkValues: (links, name) => values(wasm.render_link_values, links.flatMap(linkRow), name, LINK_LABELS),
        /** Stretch an object between points: { from, to, radius, color } for each segment, spring or cylinder. */
        segments(object, list) {
            write(list.flatMap(({ from, to, radius = 1, color = [1, 1, 1] }) => [...vector(from), ...vector(to), radius, ...vector(color)]));
            check(wasm.render_segments(object));
        },
        /**
         * Many segments in one draw call, after ChForceNetworkVSG. Segments over CAPACITY are not
         * drawn. set takes segments { from, to, value, color, radius } and the options: lines,
         * colormap or ramp [low color, high color], range of the values and radius, a number or
         * the radius at both ends of the range. It returns { shown, dropped, totalDropped }.
         */
        forceNetwork({ capacity = 10000, divisions = 12 } = {}) {
            const network = id(wasm.render_network(capacity, divisions));
            return {
                set(segments, { lines = false, colormap = "Jet", ramp, range = [0, 1], radius = 1e-3 } = {}) {
                    const map = ramp ? NONE : layout.colormaps.indexOf(colormap);
                    check(map >= 0);
                    write([...range, ...[radius, radius].flat().slice(0, 2), ...ramp ? ramp.flat() : [0, 0, 0, 0, 0, 0]],
                        segments.flatMap(({ from, to, value = 0, color = [-1, -1, -1], radius = -1 }) =>
                            [...vector(from), ...vector(to), value, ...color, radius]));
                    check(wasm.render_network_set(network, lines, map));
                    check(wasm.render_network_counts(network));
                    const [shown, dropped, totalDropped] = read(3);
                    return { shown, dropped, totalDropped };
                },
                visible(visible) { check(wasm.render_network_visible(network, visible)); },
            };
        },
        /**
         * Motion of bodies in a vibration mode, after ChModalVisualizationVSG and
         * ChModalVisualSystemIrrlicht. modes: { frequency in Hz, real, imaginary, damping } with 6
         * numbers for each body and an optional damping ratio, for all modes or none. show selects a
         * mode from 1 and returns its number in the range. panel gives the texts of the Irrlicht
         * panel; the compiled one never shows the damping ratio (compiledQuirks). poses moves the start poses to a time.
         */
        modes(modes) {
            const size = modes[0]?.real.length ?? 0;
            const damped = modes[0]?.damping !== undefined;
            write(modes.flatMap(({ frequency, real, imaginary = real.map(() => 0), damping }) => {
                check((damping !== undefined) === damped);
                check(real.length === size && imaginary.length === size);
                return [frequency, damping ?? 0, ...real, ...imaginary];
            }));
            check(wasm.render_modes(size, damped));
            return {
                show({ mode = 1, amplitude = 1, speed = 1, fixedFrequency = false } = {}) {
                    check(Number.isInteger(mode) && Math.abs(mode) < 2 ** 31);
                    const shown = wasm.render_mode(mode, amplitude, speed, fixedFrequency);
                    check(shown);
                    return shown;
                },
                panel({ compiledQuirks = false } = {}) {
                    check(typeof compiledQuirks === "boolean");
                    const [mode, amplitude, speed] = string(wasm.render_mode_panel(compiledQuirks)).split("\0");
                    return { mode, amplitude, speed };
                },
                poses(start, time) {
                    write(start.flatMap(flat));
                    check(wasm.render_mode_poses(time));
                    const v = Array.from(read(7 * start.length));
                    return start.map((_, i) => ({ position: v.slice(7 * i, 7 * i + 3), rotation: v.slice(7 * i + 3, 7 * i + 7) }));
                },
            };
        },
        /**
         * The surface and the beams of a reduced flexible body, after ChFfrfVisualizationVSG.
         * positions, rows (3 or 6 for each node), psi (row by row), triangles, solids { nodes,
         * stress (72) } and beams { nodes, rotation, stiffness (144), section }. show returns the
         * mesh and the range of the colors. Pass the mesh to update it. color is the plain color of the
         * parts without the quantity (SetColor), by default the gray of the C++.
         */
        flexibleBody({ positions, rows, psi, coordinates, triangles = [], solids = [], beams = [] }, sections = 8) {
            write([positions.length, coordinates, triangles.length, solids.length, beams.length],
                positions.flatMap((p, i) => [...vector(p), rows[i]]), psi, triangles.flat(),
                solids.flatMap(({ nodes, stress }) => [...nodes, ...stress]),
                beams.flatMap(({ nodes, rotation, stiffness, section }) => [...nodes, ...rotation, ...stiffness, ...sectionRow(section)]));
            const body = id(wasm.render_flexible(sections));
            return {
                show({ pose, q, quantity = "none", scale = 1, colormap = "Jet", range = [NaN, NaN], color = [.6, .6, .65] }, mesh = NONE) {
                    const kind = QUANTITIES.indexOf(quantity), map = layout.colormaps.indexOf(colormap);
                    check(kind >= 0 && map >= 0 && vector(color).every(x => x >= 0 && x <= 1));
                    write(flat(pose), q, range, color);
                    mesh = id(wasm.render_flexible_show(body, mesh, kind, scale, map));
                    return { mesh, range: Array.from(read(2)) };
                },
            };
        },
        /** A number in the format of the Chrono labels. */
        label: value => string(wasm.render_label(value)),
        /** The CSS color of a color map at a fraction. */
        color(name, fraction) {
            const map = layout.colormaps.indexOf(name);
            check(map >= 0 && Number.isFinite(fraction));
            return "#" + wasm.colormap(map, fraction).toString(16).padStart(6, "0");
        },
        /** Five texts for a color bar. */
        legend: (low, high, bimodal = false) => string(wasm.render_legend(low, high, bimodal)).split("\n"),
        /** Bytes of Wasm memory, for the limit tests of the encoders. */
        memoryBytes: () => wasm.memory.buffer.byteLength,
        /** A PNG file from RGBA8 pixels, at most 1024 x 1024 of them (the limit of `sensorSave`). */
        png({ width, height, data }) {
            const pointer = wasm.render_bytes(data.length) >>> 0;
            check(pointer);
            new Uint8Array(wasm.memory.buffer, pointer, data.length).set(data);
            check(wasm.render_png(width, height));
            return bytes().slice();
        },
        /** The point under a pixel that a dragged point moves to. */
        dragPoint(camera, x, y, width, height, start) {
            write(cameraOf(camera), [x, y], vector(start));
            check(wasm.render_drag(width, height));
            return Array.from(read(3));
        },
        /**
         * Build a mesh of finite elements with colored values, or update MESH. nodes: { position,
         * reference, speed, acceleration, field }. elements: { type, ... } with
         *   tetrahedron: nodes, values [von Mises strain, stress, hydrostatic strain, stress];
         *   hexahedron: nodes;
         *   beam: frames, values, section { radius, resolution }, { size: [y, z] } or { lines };
         *   shell: triangle, resolution, points, values;
         *   face: points, for contactSurfaces and loadSurfaces.
         */
        elements({ nodes = [], elements, data = "surface", range = [0, 1], colormap = "Jet", color = [1, 1, 1], smooth = false, shrink = 0, undeformed = false }, mesh = NONE) {
            const type = VALUES.indexOf(data), map = layout.colormaps.indexOf(colormap);
            check(type >= 0 && map >= 0);
            write([type, Number(smooth), shrink, Number(undeformed), ...range, map, ...vector(color), nodes.length],
                nodes.flatMap(({ position, reference = position, speed = [0, 0, 0], acceleration = [0, 0, 0], field = 0 }) =>
                    [...vector(position), ...vector(reference), ...vector(speed), ...vector(acceleration), field]),
                [elements.length], elements.flatMap(elementRow));
            return id(wasm.render_elements(mesh));
        },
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
        /** The divisions of the round shapes that are added from now on: 4 to 256, 24 by default. */
        setDivisions(divisions) {
            check(Number.isInteger(divisions) && wasm.render_divisions(divisions));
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
        /** Draw an object once for each particle { pose, color, scale, visible }. */
        setParticles(object, particles) {
            write(particles.flatMap(({ pose, color = [1, 1, 1], scale = [1, 1, 1], visible = true }) =>
                [...poseOf(pose), ...vector(color), Number(visible), ...vector(scale)]));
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
