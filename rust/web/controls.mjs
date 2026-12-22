// Panels, keys and mouse input for a display scene of render.mjs, as plain HTML elements. The
// panels and keys are those of chrono_vsg and chrono_irrlicht. The page supplies the styles.

/** Statistics of a simulation: key, label, digits after the point (undefined for a count), unit. */
const STATISTICS = [
    ["time", "Model time", 3, "s"], ["wallTime", "Wall clock time", 3, "s"],
    ["realTimeFactor", "Real-time factor", 3], ["fps", "Images per second", 1],
    ["stepTime", "CPU step", 3, "ms"], ["collisionTime", "Collision", 3, "ms"],
    ["solverTime", "Solver", 3, "ms"], ["updateTime", "Update", 3, "ms"],
    ["bodies", "Active bodies"], ["sleeping", "Sleeping bodies"], ["shafts", "Active shafts"],
    ["links", "Active links"], ["meshes", "FEA meshes"], ["contacts", "Contacts"],
    ["states", "States"], ["constraints", "Constraints"],
];
const scale = (key, value = 1) => ({ key, label: "Scale", type: "range", min: .1, max: 10, step: .1, value });
const OPTIONS = {
    Components: [
        { key: "bodies", label: "Bodies", value: true }, { key: "links", label: "Links", value: true },
        { key: "meshes", label: "FEA meshes", value: true }, { key: "springs", label: "Spring-dampers", value: true },
    ],
    Labels: [
        { key: "bodyLabels", label: "Body labels" }, { key: "bodyLabelColor", label: "Color", type: "color", value: "#cc1a1a" }, scale("bodyLabelScale"),
        { key: "linkLabels", label: "Link labels" }, { key: "linkLabelColor", label: "Color", type: "color", value: "#1a1acc" }, scale("linkLabelScale"),
        { key: "linkValue", label: "Link values", options: ["none", "force", "forceX", "forceY", "forceZ", "torque", "torqueX", "torqueY", "torqueZ"] },
        { key: "contactValue", label: "Contact values", options: ["none", "distance", "force", "normalForce", "tangentForce", "torque", "spinTorque", "rollTorque"] },
    ],
    Frames: [
        { key: "worldFrame", label: "Global frame" }, scale("worldFrameScale"),
        { key: "bodyFrames", label: "Body frames" }, scale("bodyFrameScale"),
        { key: "comFrames", label: "COM frames" }, { key: "comSymbols", label: "COM symbols" }, scale("comFrameScale"),
        { key: "linkFrames", label: "Link frames" }, scale("linkFrameScale"),
    ],
    "Collision and contact": [
        { key: "collision", label: "Collision shapes" }, { key: "collisionColor", label: "Color", type: "color", value: "#e66633" },
        { key: "contacts", label: "Contact vectors", options: ["none", "normal", "distance", "normalForce", "force"] }, scale("contactScale"),
        { key: "linkLoad", label: "Link loads", options: ["none", "force", "torque"] }, scale("linkScale"),
    ],
};
/** Size of the center of mass symbol to the size of its frame, as in the C++. */
const COM_SYMBOL = .15;
/** Images per rotation step of the F2 and F4 keys. */
const ROTATION = .02 * 180 / Math.PI;

function element(parent, tag, properties = {}) {
    const e = Object.assign(document.createElement(tag), properties);
    parent.append(e);
    return e;
}

/**
 * Add a form to PARENT. fields: { key, label, value } for a check box, { ..., options } for a list,
 * or { ..., type } with number, range, color, button or output. changed(key, value) reports input.
 * The result has the values and set(key, value).
 */
export function form(parent, fields, changed = () => {}) {
    const values = {}, inputs = {};
    for (const { key, label, value, options, type = options ? "select" : typeof value === "number" ? "number" : "checkbox", ...rest } of fields) {
        if (type === "button") {
            element(parent, "button", { type: "button", textContent: label, name: key, onclick: () => changed(key) });
            continue;
        }
        const row = element(parent, "label");
        const input = element(row, type === "select" ? "select" : type === "output" ? "output" : "input", { name: key });
        if (type === "checkbox") row.append(" " + label); else row.prepend(label + " ");
        if (options) for (const [k, option] of Object.entries(options)) input.add(new Option(option, Array.isArray(options) ? option : k));
        else if (type !== "output") Object.assign(input, { type }, type === "number" ? { step: "any" } : {}, rest);
        const read = () => type === "checkbox" ? input.checked : type === "number" || type === "range" ? input.valueAsNumber : input.value;
        const write = v => { if (type === "checkbox") input.checked = !!v; else input.value = v ?? ""; };
        write(value ?? (options ? Array.isArray(options) ? options[0] : Object.keys(options)[0] : type === "checkbox" ? false : ""));
        inputs[key] = v => { write(v); values[key] = read(); };
        values[key] = read();
        input.oninput = () => {
            const next = read();
            // An empty or incomplete number keeps the old value.
            if (typeof next === "number" && !Number.isFinite(next)) return;
            values[key] = next;
            changed(key, next);
        };
    }
    return { values, set(key, value) { inputs[key](value); } };
}

function panel(parent, title) {
    const box = element(parent, "section", { className: "panel", ariaLabel: title });
    element(box, "h2", { textContent: title });
    return box;
}

/**
 * Options for scene.symbols from the values of the panel. SIZE is the length in m of a frame with
 * the scale 1.
 */
export function symbolOptions(v, size = 1) {
    const on = (flag, factor) => flag ? size * factor : 0;
    return {
        frames: {
            world: on(v.worldFrame, v.worldFrameScale), body: on(v.bodyFrames, v.bodyFrameScale), com: on(v.comFrames, v.comFrameScale),
            link1: .7 * on(v.linkFrames, v.linkFrameScale), link2: on(v.linkFrames, v.linkFrameScale),
        },
        comSymbol: COM_SYMBOL * on(v.comSymbols, v.comFrameScale),
        contacts: v.contacts === "none" ? undefined : v.contacts, contactScale: v.contactScale,
        linkLoad: v.linkLoad === "none" ? "force" : v.linkLoad, linkScale: v.linkLoad === "none" ? 0 : v.linkScale,
    };
}

/** A color bar with five labels. show takes { title, low, high, colormap, bimodal }. */
export function colorBar(parent, scene) {
    const box = element(parent, "figure", { className: "color-bar" });
    const title = element(box, "figcaption"), bar = element(box, "div"), labels = element(box, "div");
    bar.style.height = "12px";
    labels.style.cssText = "display:flex;justify-content:space-between";
    return {
        element: box,
        show({ title: text = "", low, high, colormap = "Jet", bimodal = false }) {
            const stops = Array.from({ length: 33 }, (_, i) => scene.color(colormap, i / 32));
            title.textContent = text;
            bar.style.background = `linear-gradient(to right,${stops.join(",")})`;
            labels.replaceChildren(...scene.legend(low, high, bimodal).map(value =>
                Object.assign(document.createElement("span"), { textContent: value })));
        },
    };
}

/** The panel of scene.modes: MODES are its modes, with an optional damping ratio. */
export function modesPanel(parent, view, modes, changed = () => {}) {
    const box = panel(parent, "Modes");
    if (!modes.length) {
        element(box, "p", { textContent: "No modes" });
        return { element: box, options: {} };
    }
    const f = form(box, [
        { key: "mode", label: "Mode", type: "range", min: 1, max: modes.length, step: 1, value: 1 },
        { key: "frequency", label: "Frequency in Hz", type: "output" }, { key: "damping", label: "Damping ratio", type: "output" },
        { key: "amplitude", label: "Amplitude", value: 1, min: 0 }, { key: "speed", label: "Speed factor", value: 1, min: 0 },
        { key: "fixedFrequency", label: "Fixed frequency" },
    ], update);
    function update() {
        const { mode, amplitude, speed, fixedFrequency } = f.values;
        const { frequency, damping } = modes[view.show({ mode, amplitude, speed, fixedFrequency }) - 1];
        f.set("frequency", Number(frequency.toPrecision(4)));
        f.set("damping", damping === undefined ? "—" : Number(damping.toPrecision(3)));
        changed(f.values);
    }
    update();
    return { element: box, options: f.values };
}

/** The panel of scene.flexibleBody. options are the settings for show. showRange sets the color bar. */
export function flexiblePanel(parent, scene, changed = () => {}) {
    const box = panel(parent, "Flexible bodies");
    const names = {
        none: "None", displacement: "Displacement", vonMises: "Von Mises stress", beamTx: "Axial force", beamTy: "Shear force Y",
        beamTz: "Shear force Z", beamMx: "Torsion moment", beamMy: "Bending moment Y", beamMz: "Bending moment Z",
    };
    const f = form(box, [
        { key: "quantity", label: "Quantity", options: names }, { key: "scale", label: "Deformation scale", value: 1 },
        { key: "automatic", label: "Automatic range", value: true }, { key: "low", label: "Minimum", value: 0 }, { key: "high", label: "Maximum", value: 1 },
    ], () => { update(); changed(options); });
    const note = element(box, "p", { textContent: "Scaled bodies do not meet their joints." });
    const bar = colorBar(box, scene), options = {};
    function update() {
        const { quantity, scale, automatic, low, high } = f.values;
        Object.assign(options, { quantity, scale, range: automatic || !(low < high) ? undefined : [low, high] });
        note.hidden = scale === 1;
        bar.element.hidden = quantity === "none";
    }
    update();
    return {
        element: box,
        options,
        showRange([low, high], colormap = "Jet") {
            if (f.values.automatic) { f.set("low", low); f.set("high", high); }
            bar.show({ title: names[f.values.quantity], low, high, colormap });
        },
    };
}

/** A video of a canvas. toggle starts it, and at its next call ends it and returns the file. */
export function recorder(canvas, rate = 60) {
    let active;
    return {
        async toggle() {
            if (!active) {
                active = new MediaRecorder(canvas.captureStream(rate));
                active.start();
                return undefined;
            }
            const ending = active;
            active = undefined;
            const data = new Promise(done => { ending.ondataavailable = e => done(e.data); });
            ending.stop();
            ending.stream.getTracks().forEach(track => track.stop());
            return data;
        },
    };
}

/**
 * Connect the panels, the keys and the mouse to a scene.
 *
 * parent receives the panels. canvas receives the input. camera is an orbitCamera or a chaseCamera
 * of the scene. actions are functions for the keys that need the simulation: quit, flag (space),
 * matrices(every image or once), archive, image and record. moved(object, particle, point) receives
 * a dragged point, and undefined at its end.
 *
 * Keys: M shows the panels, N the camera panel, I the options, O the statistics. F2 and F4 rotate
 * the camera, F3 stops it. F6 saves the matrices once, F7 for each image, F8 archives the system.
 * Escape ends the simulation. With a chaseCamera the arrow keys turn and zoom, page up and down
 * raise, and 1 to 5 select the mode. Shift and the left button select and drag a point.
 */
export function createControls({ parent, canvas, scene, camera, actions = {}, moved = () => {}, changed = () => {} }) {
    const chase = "turn" in camera;
    const stop = new AbortController();
    const root = element(parent, "div", { className: "controls" });
    const main = panel(root, "Simulation"), statistics = element(main, "dl"), outputs = {};
    for (const [key, label] of STATISTICS) {
        const row = element(statistics, "div", { hidden: true });
        element(row, "dt", { textContent: label });
        outputs[key] = { row, value: element(row, "dd") };
    }
    const settings = element(main, "div"), forms = [], options = {};
    for (const [title, fields] of Object.entries(OPTIONS)) {
        const group = element(settings, "details");
        element(group, "summary", { textContent: title });
        const f = form(group, fields, (key, value) => { options[key] = value; changed(key, value); });
        Object.assign(options, f.values);
        forms.push(f);
    }
    const buttons = Object.entries({ image: "Save image", record: "Record video", quit: "Quit" }).filter(([key]) => actions[key]);
    form(main, buttons.map(([key, label]) => ({ key, label, type: "button" })), key => actions[key]());
    const place = panel(root, "Camera"), at = form(place, [{ key: "eye", label: "Location", type: "output" }, { key: "target", label: "Look-at", type: "output" }]);
    const overlay = element(canvas.parentElement, "div", { className: "labels" });
    overlay.style.cssText = "position:absolute;overflow:hidden;pointer-events:none";

    let rotation = 0, everyImage = false, view, drag;
    const toggle = box => () => { box.hidden = !box.hidden; };
    const press = {
        m: toggle(root), n: toggle(place), i: toggle(settings), o: toggle(statistics),
        F2: () => { rotation = rotation < 0 ? 1.5 * rotation : -ROTATION; }, F3: () => { rotation = 0; },
        F4: () => { rotation = rotation > 0 ? 1.5 * rotation : ROTATION; },
        " ": () => actions.flag?.(), F6: () => actions.matrices?.(false), F8: () => actions.archive?.(), Escape: () => actions.quit?.(),
        F7: () => { everyImage = !everyImage; actions.matrices?.(everyImage); },
    };
    if (chase) {
        Object.assign(press, {
            ArrowLeft: () => camera.turn(-1), ArrowRight: () => camera.turn(1), ArrowDown: () => camera.zoom(1), ArrowUp: () => camera.zoom(-1),
            PageUp: () => camera.raise(-1), PageDown: () => camera.raise(1),
        });
        ["chase", "follow", "track", "inside", "free"].forEach((mode, i) => { press[i + 1] = () => camera.mode(mode); });
    }
    const listen = (target, type, call) => target.addEventListener(type, call, { signal: stop.signal });
    if (canvas.tabIndex < 0) canvas.tabIndex = 0;
    listen(canvas, "keydown", e => {
        if (e.ctrlKey || e.altKey || e.metaKey) return;
        const call = press[e.key.length === 1 ? e.key.toLowerCase() : e.key];
        if (call) call();
        else if (chase || !camera.key(e.key, true)) return;
        e.preventDefault();
    });
    // A page does not see the release of a key or of a button that ends in another window.
    const release = () => {
        if (chase) return;
        for (const key of ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "PageUp", "PageDown"]) camera.key(key, false);
        camera.button(0, false);
        camera.button(1, false);
    };
    listen(canvas, "keyup", e => { if (!chase) camera.key(e.key, false); });
    listen(canvas, "blur", release);
    const pixel = e => {
        const box = canvas.getBoundingClientRect();
        return [e.clientX - box.left, e.clientY - box.top, box.width, box.height];
    };
    const button = e => e.button === 0 ? 0 : e.button === 2 ? 1 : undefined;
    listen(canvas, "contextmenu", e => e.preventDefault());
    listen(canvas, "pointerdown", e => {
        canvas.focus();
        const [x, y, width, height] = pixel(e);
        if (e.shiftKey && e.button === 0) {
            const ray = view && scene.ray(view, x, y, width, height), hit = ray && scene.pick(ray);
            if (hit) {
                const point = ray.origin.map((v, i) => v + hit.distance * ray.direction[i]);
                drag = { ...hit, point };
                canvas.setPointerCapture(e.pointerId);
                moved(hit.object, hit.particle, point);
            }
        } else if (!chase && button(e) !== undefined) {
            canvas.setPointerCapture(e.pointerId);
            camera.pointer(x / width, y / height);
            camera.button(button(e), true);
        }
    });
    listen(canvas, "pointermove", e => {
        const [x, y, width, height] = pixel(e);
        if (drag) moved(drag.object, drag.particle, scene.dragPoint(view, x, y, width, height, drag.point));
        else if (!chase) camera.pointer(x / width, y / height);
    });
    listen(canvas, "pointerup", e => {
        if (drag) { moved(drag.object, drag.particle, undefined); drag = undefined; }
        else if (!chase && button(e) !== undefined) camera.button(button(e), false);
    });
    listen(canvas, "pointercancel", () => {
        if (drag) moved(drag.object, drag.particle, undefined);
        drag = undefined;
        release();
    });
    listen(canvas, "wheel", e => {
        e.preventDefault();
        if (chase) camera.zoom(Math.sign(e.deltaY)); else camera.wheel(-Math.sign(e.deltaY));
    });

    return {
        element: root,
        /** Values of the panel. set changes one. */
        options,
        set(key, value) {
            const f = forms.find(f => key in f.values);
            if (!f) throw new RangeError("unknown option");
            f.set(key, value);
            options[key] = f.values[key];
            changed(key, options[key]);
        },
        /** Apply the input of one image. Pass the body pose and the time step for a chaseCamera. */
        update(body, step = 0) {
            if (rotation && !chase) camera.rotate(rotation);
            view = chase ? camera.update(body, step) : camera.update();
            const text = v => v.map(x => x.toFixed(1)).join("  ");
            at.set("eye", text(view.eye));
            at.set("target", text(view.target));
            return view;
        },
        /** Show statistics by their keys: time, wallTime, realTimeFactor, fps, bodies, contacts ... */
        show(values) {
            for (const [key, , digits, unit] of STATISTICS) {
                const value = values[key], { row, value: output } = outputs[key];
                if (value === undefined) continue;
                row.hidden = false;
                output.textContent = (digits === undefined ? value : value.toFixed(digits)) + (unit ? " " + unit : "");
            }
        },
        /** Put texts { position, text, color, scale } over the image. A point behind the camera has none. */
        labels(items) {
            const { offsetLeft, offsetTop, clientWidth: width, clientHeight: height } = canvas;
            Object.assign(overlay.style, { left: offsetLeft + "px", top: offsetTop + "px", width: width + "px", height: height + "px" });
            const points = view && items.length ? scene.project(view, items.map(i => i.position), width, height) : [];
            overlay.replaceChildren(...points.flatMap(([x, y], i) => {
                if (!Number.isFinite(x)) return [];
                const label = Object.assign(document.createElement("span"), { textContent: items[i].text });
                label.style.cssText = `position:absolute;left:${x}px;top:${y}px;white-space:pre;font-size:${12 * (items[i].scale ?? 1)}px`;
                label.style.color = items[i].color ?? "";
                return [label];
            }));
        },
        dispose() {
            stop.abort();
            root.remove();
            overlay.remove();
        },
    };
}
