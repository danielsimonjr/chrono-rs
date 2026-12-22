// Two Chrome pages exchange vehicle states through the relay, first over the
// WebSocket link and then over WebRTC data channels (the relay only signals).
// A third run has no RTCPeerConnection and falls back to the relay.
// Usage: node rust/tests/net-browser.cjs DIST_DIR RELAY_BINARY
//   DIST_DIR holds chrono.mjs, chrono-net.mjs and chrono_rs.wasm. RELAY_BINARY is the
//   `net_relay` example. The relay binds to loopback and allows the origin of the pages.
const assert = require("node:assert/strict");
const { ORIGIN, SIM, startRelay, reference, bigChecksum, node, openBrowser } = require("./net-browser-page.cjs");

async function main(folder, binary) {
    assert.ok(folder && binary, "Usage: node rust/tests/net-browser.cjs DIST_DIR RELAY_BINARY");
    const { child, address } = await startRelay(require("node:path").resolve(binary));
    const { browser, context } = await openBrowser(folder);
    try {
        const want = reference();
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
                assert.deepEqual(result.sums, [[0, 100000, bigChecksum(0)], [1, 100000, bigChecksum(1)]], mode);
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
