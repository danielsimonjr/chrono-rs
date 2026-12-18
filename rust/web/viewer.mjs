import { createColormap, palettes } from "./chrono.mjs";
import { panel } from "./panel.mjs";

const $ = name => document.querySelector(name);
const canvas = $("canvas");
const error = e => { $("#error").textContent = e.message; };

// Fixed topology, streamed nodal positions and colors, indexed surface and edges.
function renderer() {
    const gl = canvas.getContext("webgl2", { antialias: true });
    if (!gl) throw new Error("This viewer requires WebGL 2. Enable hardware acceleration and reload.");
    const program = gl.createProgram();
    function shader(type, source) {
        const shader = gl.createShader(type);
        gl.shaderSource(shader, "#version 300 es\n" + source);
        gl.compileShader(shader);
        if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
        gl.attachShader(program, shader);
        gl.deleteShader(shader);
    }
    shader(gl.VERTEX_SHADER, `
        layout(location=0) in vec3 position;
        layout(location=1) in vec3 color;
        uniform vec2 scale;
        uniform vec2 angle;
        out vec3 rgb;
        void main() {
            vec2 axis = vec2(cos(angle.x),sin(angle.x));
            float x = dot(position.xy,axis);
            float y = dot(position.xy,vec2(-axis.y,axis.x));
            float z = position.z + 0.1;
            float height = y*sin(angle.y)+z*cos(angle.y);
            float depth = y*cos(angle.y)-z*sin(angle.y);
            gl_Position = vec4(scale*vec2(x,height),depth*0.25,1.);
            rgb = color;
        }`);
    shader(gl.FRAGMENT_SHADER, `
        precision highp float;
        in vec3 rgb;
        uniform bool wire;
        out vec4 pixel;
        void main() { pixel = vec4(wire ? rgb*0.56 : rgb,1.); }`);
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    gl.enable(gl.DEPTH_TEST);
    const vertex = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vertex);
    for (let i = 0; i < 2; i++) {
        gl.enableVertexAttribArray(i);
        gl.vertexAttribPointer(i, 3, gl.FLOAT, false, 24, 12*i);
    }
    function elements(indices) {
        const buffer = gl.createBuffer();
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, buffer);
        gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(indices), gl.STATIC_DRAW);
        return buffer;
    }
    const uniform = name => gl.getUniformLocation(program, name);
    const scale = uniform("scale"), angle = uniform("angle"), wire = uniform("wire");
    let faces, lines, count;
    return {
        topology(indices) {
            const edges = [];
            for (let i = 0; i < indices.length; i += 3) {
                const [a,b,c] = indices.slice(i, i+3);
                edges.push(a,b,b,c,c,a);
            }
            count = indices.length;
            faces = elements(indices);
            lines = elements(edges);
        },
        draw(data, yaw, elevation) {
            const ratio = Math.min(devicePixelRatio, 2);
            const w = Math.round(canvas.clientWidth * ratio), h = Math.round(canvas.clientHeight * ratio);
            if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
            gl.viewport(0, 0, w, h);
            gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
            const size = Math.min(w * 0.67, h / (Math.abs(Math.sin(elevation))*1.42+0.32));
            gl.uniform2f(scale, size/w, size/h);
            gl.uniform2f(angle, yaw, elevation);
            gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
            gl.uniform1i(wire, 0);
            gl.enable(gl.POLYGON_OFFSET_FILL);
            gl.polygonOffset(1, 1);
            gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, faces);
            gl.drawElements(gl.TRIANGLES, count, gl.UNSIGNED_SHORT, 0);
            gl.disable(gl.POLYGON_OFFSET_FILL);
            gl.uniform1i(wire, 1);
            gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, lines);
            gl.drawElements(gl.LINES, count*2, gl.UNSIGNED_SHORT, 0);
        },
    };
}

async function start() {
    const response = await fetch("./chrono_rs.wasm");
    if (!response.ok) throw new Error("Place chrono_rs.wasm next to index.html and serve over HTTP.");
    const module = await WebAssembly.compile(await response.arrayBuffer());
    const color = await createColormap(module);
    const scene = renderer();
    let { shell, vertices, indices } = await panel(module);
    scene.topology(indices);
    const data = new Float32Array(vertices.length * 6);
    const palette = $("#palette");
    for (const name of palettes) palette.add(new Option(name, name));
    palette.value = "Viridis";
    let yaw = 0.53, elevation = 0.5, running = false;
    function draw() {
        for (let i = 0; i < vertices.length; i++) {
            const p = shell.node(i).position;
            const rgb = color(palette.value, Math.min(1, Math.abs(p[2])/0.3));
            data.set(p, 6*i);
            data.set([(rgb>>16)/255, ((rgb>>8)&255)/255, (rgb&255)/255], 6*i+3);
        }
        scene.draw(data, yaw, elevation);
        $("#time").value = shell.time.toFixed(3) + " s";
        $("#height").value = (1000 * shell.node((vertices.length-1)/2).position[2]).toFixed(2) + " mm";
    }
    palette.onchange = () => {
        const stops = Array.from({length: 32}, (_, i) => "#" + color(palette.value,i/31).toString(16).padStart(6,"0"));
        $("#scale").style.background = "linear-gradient(to right," + stops.join(",") + ")";
        draw();
    };
    function toggle(on) {
        running = on;
        $("#play").textContent = on ? "Pause" : "Play";
        $("#step").disabled = on;
    }
    function advance(n) {
        try {
            for (let i = 0; i < n; i++) shell.step(0.001);
            draw();
        } catch (e) { toggle(false); error(e); }
    }
    $("#play").onclick = () => toggle(!running);
    $("#step").onclick = () => advance(1);
    $("#reset").onclick = async () => {
        toggle(false);
        shell = (await panel(module)).shell;
        $("#error").textContent = "";
        draw();
    };
    $("#view").onclick = () => { yaw = 0.53; elevation = 0.5; draw(); };
    function orbit(dx,dy) {
        yaw += dx;
        elevation = Math.max(-1.55, Math.min(1.55, elevation + dy));
        draw();
    }
    canvas.onpointerdown = e => canvas.setPointerCapture(e.pointerId);
    canvas.onpointermove = e => {
        if (canvas.hasPointerCapture(e.pointerId)) orbit(e.movementX*0.01, e.movementY*0.01);
    };
    canvas.onkeydown = e => {
        if (!e.key.startsWith("Arrow")) return;
        e.preventDefault();
        orbit((e.key==="ArrowLeft")*0.1-(e.key==="ArrowRight")*0.1,
              (e.key==="ArrowUp")*0.1-(e.key==="ArrowDown")*0.1);
    };
    // Start paused near maximum deflection so the initial surface is inspectable.
    advance(220);
    palette.onchange();
    new ResizeObserver(draw).observe(canvas);
    function frame() {
        if (running) advance(3);
        requestAnimationFrame(frame);
    }
    frame();
}
start().catch(error);
