/**
 * What every create function of the package takes as its first argument: the compiled module that `load()`
 * returns, or the bytes of chrono_rs.wasm (from `fetch(...).arrayBuffer()` or `node:fs`).
 */
export type ChronoSource = WebAssembly.Module | BufferSource;

/** The location of chrono_rs.wasm beside the package. */
export declare const wasmUrl: URL;

/**
 * Compiles chrono_rs.wasm and returns the WebAssembly.Module. Without a URL the module beside the package is
 * loaded once and the same Module is returned on each call; a failed load is not cached. Node.js reads a file: URL
 * from the file system, a browser or a worker fetches it.
 * @param url another location of chrono_rs.wasm, for example on a CDN. A relative URL is resolved against the page
 *   in a browser and against the package folder elsewhere.
 */
export declare function load(url?: string | URL): Promise<WebAssembly.Module>;
