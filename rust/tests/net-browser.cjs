// Two Chrome pages exchange vehicle states through the relay, first over the
// WebSocket link and then over WebRTC data channels (the relay only signals).
// A third run has no RTCPeerConnection and falls back to the relay.
// Usage: node rust/tests/net-browser.cjs DIST_DIR RELAY_BINARY
//   DIST_DIR holds chrono.mjs, chrono-net.mjs and chrono_rs.wasm. RELAY_BINARY is the
//   `net_relay` example. The relay binds to loopback and allows the origin of the pages.
const { chromium } = require("playwright");
const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const fs = require("node:fs");
const path = require("node:path");

// A loopback origin: the pages are served by route interception and nothing listens on the port.
// A page on a public origin would need the local-network permission to reach the relay.
const ORIGIN = "http://127.0.0.1:9";
const SIM = { dt: 0.01, k: 4, c: 0.1, start: [{ x: 0, v: 0.5 }, { x: 1, v: -0.25 }], rounds: 200 };

function startRelay(binary) {
    return new Promise((resolve, reject) => {
        const child = spawn(binary, ["--bind", "127.0.0.1:0", "--origin", ORIGIN], { stdio: ["ignore", "pipe", "inherit"] });
        let text = "";
        child.stdout.on("data", chunk => {
            text += chunk;
            const match = /relay listening on (\S+)/.exec(text);
            if (match) resolve({ child, address: match[1] });
        });
        child.once("error", reject);
        child.once("exit", code => reject(new Error(`relay exited with ${code}`)));
    });
}

// The same simulation in one process, with no transport.
function reference() {
    const step = (me, other) => {
        const v = me.v + SIM.dt * (SIM.k * (other.x - me.x) - SIM.c * me.v);
        return { x: me.x + SIM.dt * v, v };
    };
    let s = [...SIM.start];
    for (let i = 0; i < SIM.rounds; i++) s = [step(s[0], s[1]), step(s[1], s[0])];
    return s;
}

// Runs in the page.
async function node({ address, room, rank, mode, sim }) {
    const { createNetNode } = await import("./chrono.mjs");
    const { NetRunner, createWebSocketLink, createWebRtcLink } = await import("./chrono-net.mjs");
    const wasm = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
    const net = await createNetNode(wasm, { rank, founders: [0, 1], keepaliveMs: 500, timeoutMs: 5000 });
    const relay = createWebSocketLink(`ws://${address}`, room, rank);
    await relay.ready;
    const options = mode === "no-webrtc" ? { RTCPeerConnectionImpl: class { constructor() { throw new Error("no WebRTC"); } } } : {};
    const link = mode === "websocket" ? relay : createWebRtcLink(relay, rank, options);
    const runner = new NetRunner(net, link);
    const step = (me, other) => {
        const v = me.v + sim.dt * (sim.k * (other.x - me.x) - sim.c * me.v);
        return { x: me.x + sim.dt * v, v };
    };
    let state = sim.start[rank];
    for (let i = 0; i < sim.rounds; i++) {
        const bytes = new Uint8Array(new Float64Array([state.x, state.v]).buffer);
        const got = await runner.allGather(bytes, { timeoutMs: 30000 });
        const other = got.packets.find(p => p.rank !== rank);
        const [x, v] = new Float64Array(other.bytes.slice().buffer);
        state = step(state, { x, v });
    }
    // A message larger than a data channel message goes through the node's fragmentation.
    const big = Uint8Array.from({ length: 100000 }, (_, i) => (i * 7 + rank) & 255);
    const round = await runner.allGather(big, { timeoutMs: 30000 });
    const sums = round.packets.map(p => [p.rank, p.bytes.length, p.bytes.reduce((a, b) => (a * 31 + b) >>> 0, 7)]);
    const direct = link.direct ? link.direct(1 - rank) : false;
    const stats = link.stats ?? null;
    await new Promise(resolve => setTimeout(resolve, 300));
    runner.shutdown();
    return { state, sums, direct, stats };
}

async function main(folder, binary) {
    assert.ok(folder && binary, "Usage: node rust/tests/net-browser.cjs DIST_DIR RELAY_BINARY");
    const { child, address } = await startRelay(path.resolve(binary));
    const browser = await chromium.launch({
        headless: true,
        executablePath: process.env.CHROMIUM_PATH,
        // Show the host addresses instead of mDNS names: the pages talk over loopback with no STUN server.
        args: ["--disable-features=WebRtcHideLocalIpsWithMdns,LocalNetworkAccessChecks"],
    });
    try {
        const context = await browser.newContext({ serviceWorkers: "block" });
        await context.route(`${ORIGIN}/**`, route => {
            const name = path.basename(new URL(route.request().url()).pathname) || "index.html";
            if (name === "index.html") return route.fulfill({ contentType: "text/html", body: "<!doctype html><title>net</title>" });
            const local = path.join(folder, name);
            if (!fs.existsSync(local)) return route.abort();
            return route.fulfill({ path: local, contentType: name.endsWith(".wasm") ? "application/wasm" : "text/javascript" });
        });
        const want = reference();
        const big = rank => Uint8Array.from({ length: 100000 }, (_, i) => (i * 7 + rank) & 255).reduce((a, b) => (a * 31 + b) >>> 0, 7);
        for (const mode of ["websocket", "webrtc", "no-webrtc"]) {
            const pages = await Promise.all([0, 1].map(async () => {
                const page = await context.newPage();
                page.on("pageerror", error => assert.fail(error.message));
                await page.goto(`${ORIGIN}/index.html`);
                return page;
            }));
            const room = `browser-${mode}`;
            const results = await Promise.all(pages.map((page, rank) => page.evaluate(node, { address, room, rank, mode, sim: SIM })));
            for (const [rank, result] of results.entries()) {
                assert.deepEqual(result.state, want[rank], `${mode} rank ${rank}`);
                assert.deepEqual(result.sums, [[0, 100000, big(0)], [1, 100000, big(1)]], mode);
            }
            if (mode === "webrtc") assert.ok(results.every(r => r.direct), "the data channels did not open: " + JSON.stringify(results));
            if (mode === "no-webrtc") assert.ok(results.every(r => !r.direct && r.stats.fallbacks === 1));
            await Promise.all(pages.map(page => page.close()));
            console.log(`net browser ${mode} ok`);
        }
    } finally {
        await browser.close();
        child.removeAllListeners("exit");
        child.kill();
    }
}

main(process.argv[2], process.argv[3]).catch(error => {
    console.error(error);
    process.exit(1);
});
