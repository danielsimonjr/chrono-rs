// Finds chrono_rs.wasm beside this file and compiles it once. Every create function of the package takes the
// result as its first argument; the module bytes also work there.

let cached = null;

/** The location of the module that ships with the package. Bundlers detect this form and emit the file. */
export const wasmUrl = new URL("./chrono_rs.wasm", import.meta.url);

function isNode() {
    return typeof process === "object" && typeof process.versions?.node === "string";
}

async function readUrl(url) {
    // Node.js 20 cannot fetch a file: URL, so read it from the file system.
    if (url.protocol === "file:" && isNode()) {
        const { readFile } = await import(/* webpackIgnore: true */ /* @vite-ignore */ "node:fs/promises");
        return WebAssembly.compile(await readFile(url));
    }
    const response = await fetch(url);
    if (!response.ok) throw new Error(`Cannot load ${url}: HTTP ${response.status}`);
    // compileStreaming needs the application/wasm type; a server without it still gets a module.
    if (typeof WebAssembly.compileStreaming === "function"
        && response.headers.get("content-type")?.split(";")[0].trim() === "application/wasm") {
        return WebAssembly.compileStreaming(response);
    }
    return WebAssembly.compile(await response.arrayBuffer());
}

/**
 * Compiles chrono_rs.wasm and returns the WebAssembly.Module. Without a URL the module beside the package is
 * loaded once and the same Module is returned on each call. A failed load is not cached.
 * @param {string | URL} [url] another location of chrono_rs.wasm, for a module served from a CDN.
 * @returns {Promise<WebAssembly.Module>}
 */
export function load(url) {
    if (url !== undefined) {
        if (!(typeof url === "string" || url instanceof URL)) {
            return Promise.reject(new TypeError("load(url) takes a string or a URL"));
        }
        const base = typeof location === "object" && location?.href ? location.href : wasmUrl;
        return readUrl(new URL(url, base));
    }
    if (!cached) {
        cached = readUrl(wasmUrl);
        cached.catch(() => { cached = null; });
    }
    return cached;
}
