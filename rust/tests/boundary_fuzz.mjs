// Boundary fuzz of the Wasm module. Usage:
//   node rust/tests/boundary_fuzz.mjs <chrono_rs.wasm> [options]
//
// Every export of the module is called with hostile arguments in a seeded random order, after
// a valid scene has been built through the JavaScript interface (rust/web/chrono.mjs). A trap
// (WebAssembly.RuntimeError), a hang (watchdog thread), memory growth above a limit and a call that
// changes the checkpointed state although it reports a rejection are defects. A debug build keeps the
// function names, so the first frames of a trap name the Rust function.
//
// Modes: `raw` calls the exports directly. `sweep` takes each export in turn and gives each parameter every hostile value. `api` calls the methods of the objects that chrono.mjs returns.
// Output: one block per defect with the seed, the iteration and the smallest call list that
// reproduces it. Exit code 1 when a defect is found. After a trap the run starts a new instance.
//
// Options (defaults are the CI run: below 60 s):
//   --seeds 1,2,3        --iterations 24     --calls 60        --seconds 0 (wall-clock cap; 0 = none)
//   --modes sweep,raw,api --sweep 120 (exports per seed)   --hang-seconds 10   --memory-mb 512   --minimize 150 (replays per defect)
//   --creators           also use every create* function of chrono.mjs as a scene (71 of them; slow on a debug build)
//   --repro seed:iteration:mode   run one iteration only, with a trace of every call
//   --grow-tests <dir>   run each *.mjs test of the folder twice (plain, and with memory.grow after every
//                        Wasm call) and report the tests that pass only without the growth
import { Worker, isMainThread, workerData, parentPort } from "node:worker_threads";
import { readFile, readdir } from "node:fs/promises";
import { spawnSync } from "node:child_process";
import { fileURLToPath, pathToFileURL } from "node:url";
import path from "node:path";

const SELF = fileURLToPath(import.meta.url);
const HOOK = new URL(import.meta.url).searchParams.has("hook");

// ---------------------------------------------------------------------------------------------
// Wasm binary: the export names with their parameter types.

function parseWasm(bytes) {
    const u8 = new Uint8Array(bytes);
    let p = 8;
    const leb = () => {
        let r = 0, s = 0, b;
        do { b = u8[p++]; r += (b & 0x7f) * 2 ** s; s += 7; } while (b & 0x80);
        return r;
    };
    const name = () => { const n = leb(); const t = Buffer.from(u8.subarray(p, p + n)).toString(); p += n; return t; };
    const types = [], funcTypes = [], exports = [];
    let importedFunctions = 0;
    while (p < u8.length) {
        const id = u8[p++], size = leb(), end = p + size;
        if (id === 1) {
            for (let n = leb(); n--;) {
                p++;
                const params = [], results = [];
                for (let k = leb(); k--;) params.push(u8[p++]);
                for (let k = leb(); k--;) results.push(u8[p++]);
                types.push({ params, results });
            }
        } else if (id === 2) {
            for (let n = leb(); n--;) {
                name(); name();
                const kind = u8[p++];
                if (kind === 0) { leb(); importedFunctions++; } else break;
            }
        } else if (id === 3) {
            for (let n = leb(); n--;) funcTypes.push(leb());
        } else if (id === 7) {
            for (let n = leb(); n--;) {
                const exportName = name(), kind = u8[p++], index = leb();
                if (kind === 0) exports.push({ name: exportName, ...types[funcTypes[index - importedFunctions]] });
            }
        }
        p = end;
    }
    return exports;
}
const I32 = 0x7f, I64 = 0x7e, F32 = 0x7d;

// ---------------------------------------------------------------------------------------------
// Random numbers and value pools.

function mulberry32(seed) {
    let a = seed >>> 0;
    const next = () => {
        a = (a + 0x6d2b79f5) >>> 0;
        let t = a;
        t = Math.imul(t ^ (t >>> 15), t | 1);
        t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    next.int = n => Math.floor(next() * n);
    next.pick = list => list[Math.floor(next() * list.length)];
    return next;
}
const mix = (...v) => v.reduce((h, x) => Math.imul(h ^ (x >>> 0), 0x9e3779b1) >>> 0, 0x811c9dc5);

const BENIGN_INT = ["0", "0", "1", "1", "2", "3", "4"];
const HOSTILE_INT = ["5", "7", "8", "16", "31", "32", "64", "100", "255", "256", "1000", "4096", "65535", "65536",
    "1048576", "16777216", "2147483647", "-1", "-2", "-2147483648", "4294967295", "12345678"];
const BENIGN_FLOAT = ["0", "1", "0.5", "2", "0.1", "9.81", "0.001", "10", "0.01"];
const HOSTILE_FLOAT = ["-0", "-1", "3", "1e-9", "1e-300", "5e-324", "1e9", "2147483648", "4294967296",
    "9007199254740992", "1e300", "-1e300", "1.7976931348623157e308", "Infinity", "-Infinity", "NaN", "NaN", "Infinity"];
const HOSTILE_BIG = ["0n", "1n", "-1n", "9223372036854775807n", "-9223372036854775808n", "4294967296n"];

function wasmArg(rng, type) {
    const hostile = rng() < 0.4;
    if (type === I32) return rng.pick(hostile ? HOSTILE_INT : BENIGN_INT);
    if (type === I64) return rng.pick(HOSTILE_BIG);
    return rng.pick(hostile ? HOSTILE_FLOAT : BENIGN_FLOAT);
}

const TEXTS = [
    "", "\0\0\0\0", "{}", "[]", "{\"a\":", "NaN", "-0", "1e999", "null",
    "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
    "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\nf 0 0 0\nf -5 1 2\nf 1 2 99999999999999999999\n",
    "v nan inf -inf\nv 1 2\nvt 1\nvn\nf 1 1 1\nf 1/1/1 2/2/2 3/3/3\n",
    "solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid\n",
    "solid x\nfacet normal 0 0 1\nouter loop\nvertex nan 0 0\nvertex 1 inf 0\nvertex 0 1\n",
    "<COLLADA><library_geometries><geometry><mesh><source id=\"p\"><float_array count=\"9\">0 0 0 1 0 0 0 1 0</float_array></source></mesh></geometry></library_geometries></COLLADA>",
    "<COLLADA><float_array count=\"99999999999\">1 2 3</float_array><p>0 1 2 3 4 5 6 7 8 9</p></COLLADA>",
    "<robot name=\"r\"><link name=\"a\"/><link name=\"b\"/><joint name=\"j\" type=\"revolute\"><parent link=\"a\"/><child link=\"b\"/><axis xyz=\"0 0 0\"/><limit lower=\"1\" upper=\"-1\"/></joint></robot>",
    "<robot name=\"r\"><link name=\"a\"/><joint name=\"j\" type=\"revolute\"><parent link=\"a\"/><child link=\"a\"/></joint></robot>",
    "{\"mass\":-1,\"radius\":null,\"x\":[1,2,3],\"y\":{\"z\":1e999}}",
    "{\"a\":{\"a\":{\"a\":{\"a\":{\"a\":{\"a\":{\"a\":{\"a\":{\"a\":1}}}}}}}}}",
    "0 0 0\n1 1 1\n2 2 2\n", "1,2,3\n4,5,6\n", "\u00ff\u00fe\ufffd\ud83d\ude00",
    "a:\n  b: [1, 2\n  c: &x 1\n  d: *y\n", "[1, 2, 3, NaN, Infinity]",
];
const textSpec = rng => {
    const kind = rng.int(10);
    if (kind < 6) return { t: "text", i: rng.int(TEXTS.length) };
    if (kind === 6) return { t: "repeat", i: rng.int(TEXTS.length), n: rng.pick([1000, 100000]) };
    if (kind === 7) return { t: "bytes", seed: rng.int(2 ** 30), n: rng.pick([1, 8, 80, 84, 200, 4096]) };
    if (kind === 8) return { t: "stl", n: rng.pick([0, 1, 2, 4294967295, 1 << 24]) };
    return { t: "doubles", seed: rng.int(2 ** 30), n: rng.pick([0, 1, 2, 3, 4, 7, 9, 13, 16, 100]) };
};
function stageBytes(spec) {
    if (spec.t === "text") return Buffer.from(TEXTS[spec.i]);
    if (spec.t === "repeat") return Buffer.from(TEXTS[spec.i].repeat(Math.ceil(spec.n / Math.max(1, TEXTS[spec.i].length))).slice(0, spec.n));
    if (spec.t === "bytes") {
        const r = mulberry32(spec.seed), b = Buffer.alloc(spec.n);
        for (let i = 0; i < b.length; i++) b[i] = r.int(256);
        return b;
    }
    if (spec.t === "stl") {
        const b = Buffer.alloc(84 + 50 * Math.min(spec.n, 2));
        b.writeUInt32LE(spec.n, 80);
        return b;
    }
    const r = mulberry32(spec.seed), b = Buffer.alloc(8 * spec.n), view = new DataView(b.buffer, b.byteOffset, b.length);
    for (let i = 0; i < spec.n; i++) view.setFloat64(8 * i, Number(eval(r.pick(r() < 0.5 ? BENIGN_FLOAT : HOSTILE_FLOAT))), true);
    return b;
}
// Allocators that return a pointer for `len` items; the fuzz writes only inside the block that they return.
const STAGERS = [["input_buffer", 1], ["mesh_values", 8], ["motion_input", 8]];

// Argument sources for the methods of the JavaScript objects.
const JS_NUM = ["0", "1", "2", "3", "-1", "-0", "0.5", "9.81", "NaN", "Infinity", "-Infinity", "1e300", "1e-300", "2**31",
    "2**32", "2**53", "Number.MAX_VALUE", "Number.MIN_VALUE", "1e9", "4", "0.001"];
const JS_OTHER = ["undefined", "null", "true", "false", "\"\"", "\"x\"", "\"rod\"", "\"explicit\"", "\"a\".repeat(100000)",
    "[]", "{}", "[0,0,0]", "[1,2,3]", "[NaN,0,0]", "[1,0,0,0]", "[0,0,0,1]", "[0,0,0,0]", "[Infinity,0,0]", "[1,2,3,4,5,6]",
    "[[1,2],[3,4]]", "new Float64Array(3)", "new Float64Array([1,2,3])", "new Array(3)", "new Array(1e6).fill(1)",
    "[0,0,1]", "[1e300,1e300,1e300]", "{mass:1}", "{mass:0}", "{mass:NaN}", "{mass:-1,position:[0,0,0]}",
    "{position:[1,2,3],radius:0.5}", "{radius:1e300}", "{box:[1,1,1]}", "{box:[0,0,0]}", "{fixed:\"yes\"}",
    "{mesh:{vertices:[[0,0,0],[1,0,0],[0,1,0]],triangles:[[0,1,2]]}}",
    "{mesh:{positions:[0,0,0,1,0,0,0,1,0],indices:[0,1,2]}}",
    "{mesh:{positions:[0,0,0,1,0,0,0,1,0],indices:[0,1,9]}}",
    "{get x() { throw new Error(\"getter\"); }}", "{length:3,0:1,1:2,2:3}", "Object.create(null)",
    "{valueOf() { return NaN; }}", "(() => 1)", "Symbol(\"s\")", "1n", "[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16]",
    "new Float64Array(1e5)", "[[0,0,0],[1,0,0],[0,1,0]]", "[0,1,2]", "{position:[0,0,0],rotation:[1,0,0,0]}",
    "{maxIterations:1e9}", "{maxIterations:-1,tolerance:NaN}", "{type:\"x\"}"];
function jsArg(rng) {
    const r = rng();
    if (r < 0.34) return rng.pick(["0", "0", "1", "1", "2", "3"]);
    if (r < 0.52) return rng.pick(JS_NUM);
    if (r < 0.60) return `[${[0, 1, 2].map(() => rng.pick(r < 0.56 ? ["0", "1", "0.5"] : JS_NUM)).join(",")}]`;
    return rng.pick(JS_OTHER);
}

// ---------------------------------------------------------------------------------------------
// Instances and scenes. The scene builders run chrono.mjs; the hook gives their instance to the fuzz.

let captured = null;
const instances = [];
// A test compiles the module again. The worker gives it the module that the supervisor compiled.
function installCapture(shared) {
    if (WebAssembly.__fuzzPatched) return;
    const realCompile = WebAssembly.compile.bind(WebAssembly);
    WebAssembly.compile = async bytes => bytes?.byteLength === shared.size ? shared.module : realCompile(bytes);
    const real = WebAssembly.instantiate.bind(WebAssembly);
    WebAssembly.instantiate = async (...a) => {
        const r = await real(...a);
        captured = r instanceof WebAssembly.Instance ? r : r.instance;
        instances.push(captured);
        return r;
    };
    WebAssembly.__fuzzPatched = true;
}

const guard = async (f) => { try { return await f(); } catch (e) { if (e instanceof WebAssembly.RuntimeError) throw e; return undefined; } };

async function sceneSystem(env) {
    const api = await env.chrono.createSystem(env.module, [0, 0, -9.81]);
    await guard(() => api.setNsc());
    const ground = await guard(() => api.addBody({ fixed: true }));
    const a = await guard(() => api.addBody({ position: [1, 0, 0], radius: 0.5 }));
    const b = await guard(() => api.addBody({ position: [2, 0, 0], box: [0.5, 0.5, 0.5] }));
    const c = await guard(() => api.addBody({ position: [3, 0, 0], capsule: [0.2, 0.5] }));
    await guard(() => api.addBody({ position: [4, 0, 0], mesh: { vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], triangles: [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]] } }));
    await guard(() => api.addRevolute(a, ground, [0, 0, 0], [0, 1, 0]));
    await guard(() => api.addSpring(a, b, 1, 10, 0.1));
    await guard(() => api.addDistance(b, ground, 2));
    await guard(() => api.addPrismatic(c, ground, [3, 0, 0], [1, 0, 0]));
    await guard(() => api.addSpherical(c, b, [2.5, 0, 0]));
    await guard(() => api.addAccumulator(a));
    await guard(() => api.addBodyMesh(b, [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1], [0, 1, 2, 0, 1, 3]));
    for (let i = 0; i < 3; i++) await guard(() => api.step(0.001));
    globalThis.__fuzz.objects.push({ name: "createSystem", api, exports: captured.exports });
}
async function sceneMesh(env) {
    const api = await env.chrono.createMesh(env.module, [0, 0, -9.81]);
    globalThis.__fuzz.objects.push({ name: "createMesh", api, exports: captured.exports });
}
const BUILTIN_SCENES = [
    { name: "system", build: sceneSystem },
    { name: "mesh", build: sceneMesh },
    { name: "bare", build: async () => {} },
];

// A test of the folder is a scene: the creators of chrono.mjs record their objects, and the state at the end
// of the test is the valid scene that the hostile calls start from.
const STUB_PROCESS_EXIT = Symbol("exit");
let sceneCounter = 0;
function testScene(file, tag) {
    return {
        name: path.basename(file),
        build: async env => {
            const log = console.log, info = console.info, table = console.table, exit = process.exit;
            console.log = console.info = console.table = () => {};
            process.exit = code => { const e = new Error("process.exit " + code); e[STUB_PROCESS_EXIT] = true; throw e; };
            try { await import(pathToFileURL(file).href + "?scene=" + tag + "." + (++sceneCounter)); } catch (e) {
                if (e instanceof WebAssembly.RuntimeError) throw e;
            } finally { console.log = log; console.info = info; console.table = table; process.exit = exit; }
        },
    };
}

// Hooks that wrap each create* export of chrono.mjs, to record what the creators return.
async function installRecorder() {
    const { registerHooks } = await import("node:module");
    registerHooks({
        load(url, context, nextLoad) {
            const r = nextLoad(url, context);
            if (!url.endsWith("/web/chrono.mjs") || r.source == null) return r;
            let source = String(r.source);
            const names = [];
            source = source.replace(/^export (async )?function (create\w+)\(/gm, (m, a, name) => { names.push(name); return (a ?? "") ? "async function " + name + "(" : "function " + name + "(";});
            source += "\nconst __fuzzRecord = (name, fn) => (...args) => {\n"
                + "  const note = v => { if (v && typeof v === 'object' && globalThis.__fuzz) globalThis.__fuzz.objects.push({ name, api: v, exports: globalThis.__fuzz.last()?.exports }); return v; };\n"
                + "  const r = fn(...args); return r instanceof Promise ? r.then(note) : note(r); };\n"
                + names.map(n => "const __w_" + n + " = __fuzzRecord(\"" + n + "\", " + n + ");\n").join("")
                + "export { " + names.map(n => "__w_" + n + " as " + n).join(", ") + " };\n";
            return { ...r, source };
        },
    });
}

// Every create* export of chrono.mjs that returns an object when it gets only the module (or the module and a
// gravity vector, or an empty options object) is a scene of its own: a fresh instance and the object.
async function creatorScenes(env) {
    const attempts = [e => [e.module], e => [e.module, [0, 0, -9.81]], e => [e.module, {}]];
    const scenes = [];
    for (const [name, fn] of Object.entries(env.chrono).sort(([a], [b]) => a < b ? -1 : 1)) {
        if (!/^create/.test(name) || typeof fn !== "function" || name === "createSystem" || name === "createMesh") continue;
        for (const args of attempts) {
            try {
                captured = null;
                globalThis.__fuzz = { objects: [], last: () => ({ exports: captured?.exports }) };
                const api = await fn(...args(env));
                if (api && typeof api === "object" && methodsOf(api).length) {
                    scenes.push({ name, build: async e => {
                        const made = await e.chrono[name](...args(e));
                        globalThis.__fuzz.objects.push({ name, api: made, exports: captured.exports });
                    } });
                    break;
                }
            } catch { /* try the next argument list */ }
        }
    }
    return scenes;
}

async function newInstance(env, iter) {
    const scene = env.scenes[env.sceneIndex(iter)];
    captured = null;
    instances.length = 0;
    globalThis.__fuzz = { objects: [], last: () => ({ exports: captured?.exports }) };
    try { await scene.build(env); } catch (e) {
        if (e instanceof WebAssembly.RuntimeError) throw e;
    }
    if (!captured) captured = await WebAssembly.instantiate(env.module);
    const exports = captured.exports;
    const objects = globalThis.__fuzz.objects.filter(o => o.exports === exports && o.api && typeof o.api === "object");
    return { exports, objects, scene: scene.name };
}

// ---------------------------------------------------------------------------------------------
// Calls. A call is plain data: {k:"raw"|"api"|"stage", name, src} so that it can be replayed and printed.

const showCall = c => c.k === "stage" ? `stage ${JSON.stringify(c.spec)} via ${c.via}` : c.k === "raw" ? `wasm.${c.name}(${c.src})` : `${c.on}#${c.obj}.${c.name}(${c.src})`;
const evalArgs = src => new Function(`return [${src}];`)();

function pickRaw(env, rng, position) {
    const { exports } = env;
    let e;
    if (rng() < 0.7) e = env.order[position % env.order.length];
    else e = exports[rng.int(exports.length)];
    if (rng() < 0.08) {
        const [via] = rng.pick(STAGERS);
        return { k: "stage", via, spec: textSpec(rng) };
    }
    if (env.skipMethods.has(e.name)) return null;
    return { k: "raw", name: e.name, src: e.params.map(t => wasmArg(rng, t)).join(", ") };
}
// Sweep: one export per iteration. Each parameter takes every hostile value in turn while the others stay benign.
function sweepList(env, iter) {
    const e = env.order[iter % env.order.length];
    if (env.skipMethods.has(e.name)) return [];
    const pool = t => t === I32 ? [...BENIGN_INT, ...HOSTILE_INT] : t === I64 ? HOSTILE_BIG : [...BENIGN_FLOAT, ...HOSTILE_FLOAT];
    const base = e.params.map(t => t === I32 ? "1" : t === I64 ? "1n" : "1");
    const list = [];
    if (!e.params.length) list.push({ k: "raw", name: e.name, src: "" });
    e.params.forEach((t, i) => {
        for (const v of new Set(pool(t))) {
            const args = base.slice();
            args[i] = v;
            list.push({ k: "raw", name: e.name, src: args.join(", ") });
        }
    });
    return list;
}

const methodCache = new WeakMap();
function methodsOf(api) {
    let m = methodCache.get(api);
    if (!m) { m = Object.entries(api).filter(([, v]) => typeof v === "function").map(([k, v]) => [k, v.length]).sort(); methodCache.set(api, m); }
    return m;
}
function pickApi(env, rng, inst) {
    const usable = inst.objects.map((o, i) => [o, i]).filter(([o]) => methodsOf(o.api).length);
    if (!usable.length) return null;
    const [o, obj] = usable[rng.int(usable.length)];
    const methods = methodsOf(o.api);
    const [name, arity] = methods[rng.int(methods.length)];
    if (env.skipMethods.has(name)) return null;
    const n = rng.int(4) + Math.max(arity, 1);
    return { k: "api", obj, on: o.name, name, src: Array.from({ length: Math.min(n, 6) }, () => jsArg(rng)).join(", ") };
}

function frames(stack) {
    const out = [];
    for (const line of String(stack).split("\n")) {
        const m = /at (.+?) \(wasm:\/\/[^)]*wasm-function\[(\d+)\]/.exec(line);
        if (m) out.push(m[1].replace(/::h[0-9a-f]{16}$/, ""));
    }
    return out;
}
function trapSignature(e) {
    if (e instanceof WebAssembly.RuntimeError) {
        const f = frames(e.stack);
        const own = f.find(n => n.startsWith("chrono_rs::")) ?? f[0] ?? "unknown";
        const kind = f.find(n => /^(core|alloc|std)::/.test(n)) ?? "";
        return { sig: `trap ${e.message} ${kind} in ${own}`, frames: f.slice(0, 6) };
    }
    if (e instanceof RangeError && /call stack/i.test(e.message)) return { sig: "stack overflow", frames: [] };
    return null;
}

function snapshot(exports) {
    const parts = [];
    for (let kind = 0; kind <= 4; kind++) {
        const n = exports.checkpoint_save(kind);
        parts.push(n > 0 ? Buffer.from(new Uint8Array(exports.memory.buffer, exports.checkpoint_buffer() >>> 0, n)).toString("base64") : "");
    }
    return parts.join("|");
}
// A call reports a rejection with false (0), -1, 0 items or NaN. A float result is a rejection only when it is NaN,
// and the constructors (add_*) return the index 0 of the first item.
const CONSTRUCTOR = /^(add|new|create|push|register|install|open|begin|build|make)_|_(add|new|create|install)(_|$)/;
// These exports return a count, index, or tri-state flag (-1/0/1) and change the state on success: 0 is a valid result, only -1 refuses.
const COUNT = new Set(["collision_proximities", "mbs_parser_load", "mbs_parser_populate", "mbs_parser_depopulate", "mbs_parser_attach", "mbs_parser_apply", "mbs_parser_write_output", "rig_parser_load", "rig_parser_register", "rig_parser_create", "rig_parser_advance", "rig_parser_write_output", "fluid_parser_load", "fluid_parser_data", "fluid_parser_create", "fluid_parser_set_output_dir", "fluid_parser_output", "fluid_parser_write_output", "vehicle_parser_load", "vehicle_parser_create", "vehicle_parser_advance", "convex_decomposition_compute", "convex_decomposition_hacd_compute", "crm_patch_synchronize", "sph_run_synchronize", "tdpf_hydro_init", "object_update", "ros_manager_register", "granular_omp_settle", "granular_dem_settle", "fmi_external_load", "function_law_sine_step", "math_change_case", "manager_attach_fsi", "manager_update", "manager_reconstruct", "granular_terrain_synchronize", "scm_remove_active_domains", "precice_points", "precice_mbs_file", "precice_mbs_yaml_file", "syn_agent_open", "syn_fb_call", "ros_subscription_open", "net_set_capacity", "system_shafts_remove_all", "markers_remove_all", "forces_remove_all", "peri_remove_node", "manager_sprites", "generator_create", "multicore_system_resume_timed", "contact_object", "fea_extruder_update", "sph_run_move_particles", "sph_run_find_in_box", "sph_find_in_box", "sph_run_free_surface", "fsi_interface_mesh", "system_freewheel_setup", "urdf_parser_custom_begin", "urdf_parser_motor", "system_meshes_remove_all", "system_remove_all_external", "sph_fsi_synchronize", "cosim_terrain_settle", "fmi_external_debug_logging", "syn_manager_packet", "syn_manager_deliver", "step_timed_resume", "fea_step_timed_resume", "modal_analysis_resume", "cms_reduce_resume", "fea_step_extruder", "fea_step_extruder_update", "ffrf_body_node_cloud", "ffrf_body_contact_box", "shaft_try_sleeping"]);
const rejected = (call, env, r) => {
    if (typeof r === "number" && Number.isNaN(r)) return true;
    if (env.resultTypes.get(call.name) !== I32) return false;
    return r === -1 || (r === 0 && !CONSTRUCTOR.test(call.name) && !COUNT.has(call.name));
};

// Position, velocity, orientation and spin of the bodies of the system scene must stay finite.
function bodyCount(exports) { try { return exports.body_count(); } catch { return 0; } }
// A removed body keeps its slot and reads NaN (body_present is false): only bodies present must stay finite.
function bodiesFinite(exports, count) {
    for (let id = 0; id < count; id++) {
        if (exports.body_present && !exports.body_present(id)) continue;
        for (let i = 0; i < 13; i++) if (!Number.isFinite(exports.state(id, i))) return false;
    }
    return true;
}

function publish(env, text) {
    const c = env.control;
    if (!c) return;
    const bytes = Buffer.from(text).subarray(0, 1500);
    env.text.set(bytes, 0);
    Atomics.store(env.counter, 2, bytes.length);
    Atomics.add(env.counter, 0, 1);
}

// Run a list of calls on a new instance. Returns null, or {index, signature, kind, frames, detail}.
async function runList(env, iter, list, options = {}, first = null) {
    publish(env, `new instance, scene ${env.scenes[env.sceneIndex(iter)].name}, iteration ${iter}`);
    const inst = first ?? await newInstance(env, iter);
    const { exports } = inst;
    const stateCheck = options.stateCheck && typeof exports.checkpoint_save === "function";
    const mem = exports.memory;
    let limit = env.memoryBytes;
    const baseline = mem.buffer.byteLength;
    const watched = inst.scene === "system" && typeof exports.body_count === "function" && typeof exports.state === "function";
    for (let i = 0; i < list.length; i++) {
        const call = list[i];
        publish(env, showCall(call));
        if (env.trace) console.log(`  [${i}] ${showCall(call)}`);
        let before = "", result, thrown = null;
        const bodies = watched ? bodyCount(exports) : 0;
        const finite = watched && bodiesFinite(exports, bodies);
        if (call.k === "stage") {
            const bytes = stageBytes(call.spec);
            const asDoubles = call.via !== "input_buffer";
            const count = asDoubles ? Math.floor(bytes.length / 8) : bytes.length;
            const size = asDoubles ? count * 8 : count;
            try {
                const ptr = exports[call.via](count) >>> 0;
                if (ptr && size) new Uint8Array(mem.buffer, ptr, size).set(bytes.subarray(0, size));
            } catch (e) { thrown = e; }
        } else {
            try {
                if (stateCheck) before = snapshot(exports);
                const args = evalArgs(call.src);
                result = call.k === "raw" ? exports[call.name](...args) : await inst.objects[call.obj].api[call.name](...args);
                // An allocator that returns a block may grow the memory by the size that the call asked for.
                const item = call.k === "raw" && result ? STAGERS.find(([name]) => name === call.name)?.[1] : undefined;
                if (item) limit += item * (Number(args[0]) >>> 0);
            } catch (e) { thrown = e; }
        }
        if (thrown) {
            const t = trapSignature(thrown);
            if (t) return { index: i, kind: "trap", signature: t.sig, frames: t.frames, detail: `${thrown.name}: ${thrown.message}` };
            if (call.k === "raw" && !(thrown instanceof TypeError || thrown instanceof RangeError)) {
                return { index: i, kind: "internal", signature: `internal ${thrown.message}`, frames: [], detail: String(thrown) };
            }
        }
        if (finite && call.k !== "stage" && bodyCount(exports) === bodies && !bodiesFinite(exports, bodies)) {
            return { index: i, kind: "poison", signature: `poison ${call.k} ${call.name}`, frames: [],
                detail: thrown ? "a rejected call left a non-finite body state" : `returned ${String(result)}, a body state is not finite` };
        }
        if (mem.buffer.byteLength - baseline > limit) {
            return { index: i, kind: "memory", signature: `memory ${call.name ?? call.via}`, frames: [],
                detail: `${(mem.buffer.byteLength / 2 ** 20).toFixed(0)} MiB after the call` };
        }
        if (stateCheck && call.k !== "stage" && (thrown ? call.k === "api" : rejected(call, env, result))) {
            let after;
            try { after = snapshot(exports); } catch (e) { const t = trapSignature(e); if (t) return { index: i, kind: "trap", signature: t.sig, frames: t.frames, detail: "in snapshot" }; throw e; }
            if (after !== before) {
                return { index: i, kind: "state", signature: `state ${call.k} ${call.name}`, frames: [],
                    detail: thrown ? `rejected with ${thrown.constructor.name}: ${String(thrown.message).slice(0, 80)}` : `returned ${String(result)}` };
            }
        }
    }
    return null;
}

async function minimize(env, iter, list, found, stateCheck) {
    const last = list[found.index];
    let body = list.slice(0, found.index);
    let n = 2, budget = env.minimize;
    const holds = async candidate => {
        budget--;
        try {
            const r = await runList(env, iter, [...candidate, last], { stateCheck });
            return r && r.signature === found.signature;
        } catch { return false; }
    };
    if (await holds([])) return [last];
    while (body.length >= 2 && budget > 0) {
        const size = Math.ceil(body.length / n);
        let reduced = false;
        for (let i = 0; i < body.length && budget > 0; i += size) {
            const candidate = body.slice(0, i).concat(body.slice(i + size));
            if (await holds(candidate)) { body = candidate; n = Math.max(n - 1, 2); reduced = true; break; }
        }
        if (!reduced) { if (n >= body.length) break; n = Math.min(body.length, n * 2); }
    }
    return [...body, last];
}

// ---------------------------------------------------------------------------------------------
// The worker: runs the iterations of one mode and reports defects.

async function worker() {
    const d = workerData;
    installCapture({ module: d.module, size: d.wasmSize });
    if (d.scenes === "tests") await installRecorder();
    const chrono = await import("../web/chrono.mjs");
    const env = { ...d, chrono, control: d.shared, counter: new Int32Array(d.shared), text: new Uint8Array(d.shared, 16) };
    env.memoryBytes = d.memoryMb * 2 ** 20;
    env.skipMethods = new Set(d.skip);
    env.resultTypes = new Map(d.exports.map(e => [e.name, e.results[0]]));
    env.exports = d.exports.filter(e => e.name !== "memory");
    if (d.scenes === "tests") {
        const files = (await readdir(d.testsDir)).filter(f => f.endsWith(".mjs") && !d.skipScenes.includes(f) && new RegExp(d.testFilter).test(f)).sort();
        env.scenes = files.map(f => testScene(path.resolve(d.testsDir, f), String(d.seed)));
        env.sceneIndex = iter => (iter + d.seed * 131) % env.scenes.length;
    } else {
        env.scenes = BUILTIN_SCENES.slice();
        if (d.mode !== "sweep" && d.creators) env.scenes.push(...await creatorScenes(env));
        if (d.mode === "api") env.scenes = env.scenes.filter(scene => scene.name !== "bare");
        env.sceneIndex = iter => d.mode === "sweep" ? Math.floor(iter / (env.exports.length - 1)) % 2 : (iter + d.seed * 7) % env.scenes.length;
    }
    const rng0 = mulberry32(mix(d.seed, 7));
    env.order = env.exports.slice();
    for (let i = env.order.length - 1; i > 0; i--) { const j = rng0.int(i + 1); [env.order[i], env.order[j]] = [env.order[j], env.order[i]]; }
    const seen = new Set(d.known);
    const cover = { iterations: 0, calls: 0, exports: new Set(), scenes: new Set(), stoppedByClock: false };
    const report = (f, extra) => parentPort.postMessage({ type: "finding", finding: { seed: d.seed, mode: d.mode, ...f, ...extra } });
    for (let iter = d.startIteration; iter < d.iterations; iter++) {
        if (Date.now() > d.deadline) { cover.stoppedByClock = true; break; }
        Atomics.store(env.counter, 1, iter);
        const sceneName = env.scenes[env.sceneIndex(iter)].name;
        let inst0;
        publish(env, "new instance, scene " + sceneName + ", iteration " + iter);
        try { inst0 = await newInstance(env, iter); } catch (e) {
            const t = trapSignature(e);
            if (t) { if (!seen.has("scene " + t.sig)) { seen.add("scene " + t.sig); report({ kind: "trap", signature: "scene " + t.sig, iteration: iter, frames: t.frames, scene: sceneName, detail: "trap while the test " + sceneName + " builds its scene", list: [], original: 0 }); } }
            else report({ kind: "harness", signature: "harness " + String(e.message).slice(0, 100), iteration: iter, scene: sceneName, detail: String(e.stack ?? e).slice(0, 1500), list: [] });
            continue;
        }
        const rng = mulberry32(mix(d.seed, iter, d.mode === "raw" ? 1 : 2));
        const stateCheck = iter % 2 === 1;
        const list = d.mode === "sweep" ? sweepList(env, iter) : [];
        for (let j = 0; j < d.calls && d.mode !== "sweep"; j++) {
            const c = d.mode === "raw" ? pickRaw(env, rng, iter * d.calls + j) : pickApi(env, rng, inst0);
            if (!c || (stateCheck && c.k === "stage")) continue;
            list.push(c);
        }
        cover.iterations++; cover.calls += list.length; cover.scenes.add(sceneName);
        for (const c of list) cover.exports.add(c.k === "raw" ? c.name : c.k === "api" ? c.on + "." + c.name : c.via);
        let from = 0, first = inst0;
        while (from < list.length) {
            const part = list.slice(from);
            let found;
            try { found = await runList(env, iter, part, { stateCheck }, first); } catch (e) {
                report({ kind: "harness", signature: "harness " + String(e.message).slice(0, 100), iteration: iter, scene: sceneName, detail: String(e.stack ?? e).slice(0, 1500), list: [] });
                break;
            }
            first = null;
            if (!found) break;
            const known = seen.has(found.signature);
            seen.add(found.signature);
            if (!known) {
                const min = await minimize(env, iter, part, found, stateCheck);
                report({ ...found, iteration: iter, list: min.map(showCall), original: part.length, scene: sceneName });
            }
            from += found.index + 1;
        }
    }
    parentPort.postMessage({ type: "done", cover: { ...cover, exports: cover.exports.size, scenes: cover.scenes.size } });
}

// ---------------------------------------------------------------------------------------------
// The supervisor: one worker per (mode, seed). A call that runs longer than the limit is a hang.

function option(args, name, fallback) {
    const i = args.indexOf(`--${name}`);
    return i < 0 ? fallback : args[i + 1];
}

// A module with three planted defects checks the detectors: trap_nan traps on a NaN argument, hang never
// returns for -1, and grow adds the requested pages. The fuzz must report exactly these three.
function plantedModule() {
    const u = (...v) => v;
    const section = (id, body) => [id, body.length, ...body];
    const body = code => [code.length, ...code];
    return new Uint8Array([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00,
        ...section(1, u(2, 0x60, 1, 0x7c, 0, 0x60, 1, 0x7f, 0)),
        ...section(3, u(3, 0, 1, 1)),
        ...section(5, u(1, 0, 1)),
        ...section(7, u(4, 6, ...Buffer.from("memory"), 2, 0, 8, ...Buffer.from("trap_nan"), 0, 0, 4, ...Buffer.from("hang"), 0, 1, 4, ...Buffer.from("grow"), 0, 2)),
        ...section(10, u(3,
            ...body(u(0, 0x20, 0, 0x20, 0, 0x62, 0x04, 0x40, 0x00, 0x0b, 0x0b)),
            ...body(u(0, 0x20, 0, 0x41, 0x7f, 0x46, 0x04, 0x40, 0x03, 0x40, 0x0c, 0x00, 0x0b, 0x0b, 0x0b)),
            ...body(u(0, 0x20, 0, 0x40, 0x00, 0x1a, 0x0b)))),
    ]);
}

async function supervisor() {
    const args = process.argv.slice(2);
    const selftest = args.includes("--selftest");
    if (selftest) args.unshift("planted", "--modes", "sweep", "--seeds", "1", "--sweep", "3", "--hang-seconds", "2", "--memory-mb", "8");
    const wasmPath = args[0];
    if (!wasmPath || wasmPath.startsWith("--")) { console.error("usage: node boundary_fuzz.mjs <chrono_rs.wasm> [options]"); process.exit(2); }
    const bytes = selftest ? plantedModule() : await readFile(wasmPath);
    const exports = parseWasm(bytes);
    const module = await WebAssembly.compile(bytes);
    const seeds = option(args, "seeds", "1,2,3").split(",").map(Number);
    const modes = option(args, "modes", "sweep,raw,api").split(",");
    const iterations = Number(option(args, "iterations", 24));
    const calls = Number(option(args, "calls", 60));
    const seconds = Number(option(args, "seconds", 0)); // 0: bounded by the iteration counts only
    const hangMs = Number(option(args, "hang-seconds", 10)) * 1000;
    const sweepCount = Number(option(args, "sweep", 120));
    const memoryMb = Number(option(args, "memory-mb", 512));
    const minimizeBudget = Number(option(args, "minimize", 150));
    const repro = option(args, "repro", "");
    const scenes = option(args, "scenes", "builtin");
    const creators = args.includes("--creators");
    const testsDir = option(args, "tests-dir", path.join(path.dirname(SELF)));
    const testFilter = option(args, "test-filter", ".");
    const skipScenes = [];
    const deadline = seconds > 0 ? Date.now() + seconds * 1000 : Infinity;
    const findings = new Map();
    const skip = new Set();
    const known = [];
    console.log(`boundary fuzz: ${exports.length} exports, seeds ${seeds}, modes ${modes}, iterations ${iterations}, sweep ${sweepCount}, calls ${calls}`);
    const jobs = [];
    for (const seed of seeds) for (const mode of modes) jobs.push({ seed, mode });
    if (repro) {
        const [seed, iteration, mode] = repro.split(":");
        jobs.length = 0;
        jobs.push({ seed: Number(seed), mode, only: Number(iteration) });
    }
    for (const job of jobs) {
        let startIteration = job.only ?? 0;
        const last = job.only === undefined ? (job.mode === "sweep" ? sweepCount : iterations) : job.only + 1;
        const jobDeadline = seconds > 0 ? Math.min(deadline, Date.now() + (seconds * 1000) / jobs.length) : Infinity;
        while (startIteration < last && Date.now() < jobDeadline) {
            const shared = new SharedArrayBuffer(16 + 1536);
            const counter = new Int32Array(shared);
            const w = new Worker(SELF, { workerData: { module, exports, shared, seed: job.seed, mode: job.mode, iterations: last, startIteration,
                calls, deadline: jobDeadline, memoryMb, wasmSize: bytes.length, minimize: minimizeBudget, skip: [...skip], known, trace: Boolean(repro), scenes, creators, testsDir, testFilter, skipScenes }, argv: [wasmPath] });
            let finished = false;
            w.on("message", m => {
                if (m.type === "done") {
                    finished = true;
                    const c = m.cover;
                    console.log(`  ${job.mode} seed ${job.seed}: ${c.iterations} iterations, ${c.calls} calls, ${c.exports} distinct exports or methods, ${c.scenes} scenes${c.stoppedByClock ? ", STOPPED BY THE CLOCK" : ""}`);
                }
                if (m.type === "finding" && !findings.has(m.finding.signature)) {
                    findings.set(m.finding.signature, m.finding);
                    known.push(m.finding.signature);
                    printFinding(m.finding);
                }
            });
            w.on("error", e => {
                finished = true;
                const f = { kind: "harness", signature: `harness ${e.message.slice(0, 100)}`, seed: job.seed, iteration: counter[1], mode: job.mode, detail: String(e.stack).slice(0, 1500), list: [] };
                if (!findings.has(f.signature)) { findings.set(f.signature, f); printFinding(f); }
            });
            const exited = new Promise(r => w.on("exit", r));
            let lastBeat = -1, lastChange = Date.now(), hung = null;
            while (!finished) {
                await Promise.race([exited, new Promise(r => setTimeout(r, 250))]);
                if (finished) break;
                const beat = Atomics.load(counter, 0);
                if (beat !== lastBeat) { lastBeat = beat; lastChange = Date.now(); continue; }
                if (Date.now() - lastChange > hangMs) {
                    const n = Atomics.load(counter, 2);
                    hung = { call: Buffer.from(new Uint8Array(shared, 16, n)).toString(), iteration: Atomics.load(counter, 1) };
                    break;
                }
            }
            if (hung) {
                await w.terminate();
                if (hung.call.startsWith("new instance")) {
                    skipScenes.push(/scene (\S+),/.exec(hung.call)?.[1] ?? "");
                    console.log("slow scene skipped: " + hung.call);
                    startIteration = hung.iteration + 1;
                    continue;
                }
                const name = /(?:^|\.)(\w+)\(/.exec(hung.call)?.[1];
                const f = { kind: "hang", signature: `hang ${name ?? hung.call.slice(0, 60)}`, seed: job.seed, iteration: hung.iteration, mode: job.mode,
                    detail: `no return after ${hangMs / 1000} s`, list: [hung.call], original: 0 };
                if (!findings.has(f.signature)) { findings.set(f.signature, f); known.push(f.signature); printFinding(f); }
                if (name) skip.add(name);
                startIteration = hung.iteration + 1;
                continue;
            }
            await exited;
            break;
        }
    }
    console.log(`boundary fuzz: ${findings.size} defect${findings.size === 1 ? "" : "s"}`);
    if (selftest) {
        const kinds = [...findings.values()].map(f => f.kind).sort().join();
        const ok = kinds === "hang,memory,trap";
        console.log(ok ? "selftest: the trap, the hang and the memory growth were found" : `selftest FAILED: found ${kinds || "nothing"}`);
        process.exit(ok ? 0 : 1);
    }
    process.exit(findings.size ? 1 : 0);
}

function printFinding(f) {
    console.log(`\nDEFECT ${f.kind}: ${f.signature}`);
    console.log(`  repro: node rust/tests/boundary_fuzz.mjs <wasm> --repro ${f.seed}:${f.iteration}:${f.mode}   scene ${f.scene ?? "-"}`);
    if (f.detail) console.log(`  ${f.detail}`);
    if (f.frames?.length) console.log(`  frames: ${f.frames.join(" <- ")}`);
    if (f.list?.length) {
        console.log(`  smallest call list (${f.list.length} of ${f.original ?? "?"}):`);
        for (const line of f.list) console.log(`    ${line.length > 300 ? line.slice(0, 300) + "..." : line}`);
    }
}

// ---------------------------------------------------------------------------------------------
// Growth hook and test runner: a test of the folder runs again with memory.grow after every Wasm call,
// which detaches every view of memory.buffer that a wrapper kept across a call.

// A pointer accessor only returns the address of a buffer that exists. It never allocates, so a view that
// is read before the accessor call stays valid. Every other export may grow the memory.
const ACCESSOR = /^(output_buffer|checkpoint_buffer|diagnostic_buffer|mesh_text|urdf_text|surface_bytes|syn_bytes|visual_buffer|emitter_data|emitter_collector_data|path_view_pixels|color_camera_buffer|image_output|urdf_coords|urdf_rates|load_buffer|hydraulic_input|emitter_buffer)$/;
function installGrowHook() {
    const real = WebAssembly.instantiate.bind(WebAssembly);
    const wrap = instance => {
        const exports = instance.exports, wrapped = {};
        for (const [key, v] of Object.entries(exports)) {
            wrapped[key] = typeof v !== "function" || ACCESSOR.test(key) ? v
                : (...a) => { const r = v(...a); exports.memory.grow(0); return r; };
        }
        return { exports: wrapped };
    };
    WebAssembly.instantiate = async (...a) => {
        const r = await real(...a);
        return r instanceof WebAssembly.Instance ? wrap(r) : { ...r, instance: wrap(r.instance) };
    };
}

async function growTests(dir, wasm) {
    const files = (await readdir(dir)).filter(f => f.endsWith(".mjs") && f !== path.basename(SELF)).sort();
    const failures = [];
    for (const f of files) {
        const run = (...pre) => spawnSync(process.execPath, [...pre, path.join(dir, f), wasm], { encoding: "utf8", timeout: 300000, cwd: process.cwd() });
        const plain = run();
        if (plain.status !== 0) continue;
        const grown = run("--import", `${new URL(import.meta.url).href}?hook`);
        if (grown.status !== 0) {
            const trace = `${grown.stderr}`.split("\n").filter(l => /chrono\.mjs|Error/.test(l)).slice(0, 4).join(" | ");
            failures.push(f);
            console.log(`GROW ${f}: ${trace}`);
        }
    }
    console.log(`grow tests: ${failures.length} of ${files.length} fail only with memory growth`);
    process.exit(failures.length ? 1 : 0);
}

if (HOOK) installGrowHook();
else if (!isMainThread) await worker();
else if (process.argv.includes("--grow-tests")) {
    const a = process.argv.slice(2);
    await growTests(option(a, "grow-tests", "rust/tests"), a[0]);
} else await supervisor();
