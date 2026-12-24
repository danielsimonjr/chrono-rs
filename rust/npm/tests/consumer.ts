// Compiled with tsc --strict against the installed package by rust/npm/tests/tarball.sh, once with
// --moduleResolution node16 and once with bundler. A declaration that breaks either mode fails the test.
import { load, createSystem, wasmUrl, palettes, type ChronoSource, type Vec3 } from "@danielsimonjr/chronojs";
import { NetRunner, RELAY, createWebSocketLink } from "@danielsimonjr/chronojs/net";
import { createRenderScene } from "@danielsimonjr/chronojs/render";
import { createRenderer } from "@danielsimonjr/chronojs/render-gpu";
import { createControls } from "@danielsimonjr/chronojs/controls";
import { rayTracer } from "@danielsimonjr/chronojs/ray-tracer";
import { gpuSph } from "@danielsimonjr/chronojs/sph-gpu";
import { gpuSoilContact } from "@danielsimonjr/chronojs/scm-gpu";

const module: WebAssembly.Module = await load();
const other: Promise<WebAssembly.Module> = load(new URL("https://example.org/chrono_rs.wasm"));
const source: ChronoSource = module;
const bytes: ChronoSource = new Uint8Array(8);
const gravity: Vec3 = [0, -9.81, 0];
const system = await createSystem(source, gravity);
const url: URL = wasmUrl;
const names: readonly string[] = palettes;
const hello: number = RELAY.HELLO;
void [other, bytes, system, url, names, hello, NetRunner, createWebSocketLink, createRenderScene, createRenderer,
    createControls, rayTracer, gpuSph, gpuSoilContact];
// @ts-expect-error the gravity vector has three components
await createSystem(module, [0, 1]);
// @ts-expect-error load takes a string or a URL
await load(42);
