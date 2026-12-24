// Resolve hooks of use-installed.mjs: rust/web/X.mjs becomes the entry point of the installed package that
// exports the same functions, resolved through its exports map from the application folder.
const ENTRIES = {
    "chrono.mjs": "", "chrono-net.mjs": "/net", "render.mjs": "/render", "render-gpu.mjs": "/render-gpu",
    "controls.mjs": "/controls", "ray-tracer.mjs": "/ray-tracer", "sph-gpu.mjs": "/sph-gpu", "scm-gpu.mjs": "/scm-gpu",
};
let app, web;

export function initialize(data) {
    ({ app, web } = data);
}

export async function resolve(specifier, context, next) {
    const result = await next(specifier, context);
    if (!result.url.startsWith(web)) return result;
    const name = result.url.slice(web.length);
    if (!(name in ENTRIES)) throw new Error(`${context.parentURL} imports ${name}, which is not a public entry point`);
    const installed = await next(`@danielsimonjr/chronojs${ENTRIES[name]}`, { ...context, parentURL: app });
    if (!installed.url.includes("/node_modules/@danielsimonjr/chronojs/")) throw new Error(`${installed.url} is not installed`);
    return installed;
}

export async function load(url, context, next) {
    if (url.startsWith(web)) throw new Error(`${url} of the source tree was loaded`);
    return next(url, context);
}
