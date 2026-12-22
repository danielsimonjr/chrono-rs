// A native WebRTC peer (the `net_peer` example) and a Chrome page form a
// two-node group through the relay. The test runs both ways: the native peer
// as rank 0 (it makes the offer, the page answers) and as rank 1 (the page
// makes the offer, the native peer answers). Both sides must reach the states
// of the run without a transport and must talk over data channels.
//
// Usage: node rust/net/tests/native-browser.cjs DIST_DIR RELAY_BINARY PEER_BINARY
//   DIST_DIR holds chrono.mjs, chrono-net.mjs and chrono_rs.wasm (as for rust/tests/net-browser.cjs).
//   RELAY_BINARY is the `net_relay` example of chrono_rs. PEER_BINARY is the `net_peer` example of chrono_net.
// The environment variable CHRONO_NET_PEER_BIND sets the UDP address of the native peer
// (default: the loopback address).
const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const path = require("node:path");
const { ORIGIN, SIM, startRelay, reference, bigChecksum, node, openBrowser } = require("../../tests/net-browser-page.cjs");

function startPeer(binary, rank, address, room) {
    const args = [String(rank), address, room];
    if (process.env.CHRONO_NET_PEER_BIND) args.push(process.env.CHRONO_NET_PEER_BIND);
    const child = spawn(binary, args, { stdio: ["ignore", "pipe", "inherit"] });
    let out = "";
    child.stdout.on("data", chunk => (out += chunk));
    const done = new Promise((resolve, reject) => {
        child.once("error", reject);
        child.once("exit", code => (code === 0 ? resolve(out) : reject(new Error(`the native peer exited with ${code}: ${out}`))));
    });
    return { child, done };
}

const bits = x => new BigUint64Array(new Float64Array([x]).buffer)[0].toString(16).padStart(16, "0");

async function main(folder, relayBinary, peerBinary) {
    assert.ok(folder && relayBinary && peerBinary, "Usage: node native-browser.cjs DIST_DIR RELAY_BINARY PEER_BINARY");
    const { child: relay, address } = await startRelay(path.resolve(relayBinary));
    const { browser, context } = await openBrowser(folder);
    const want = reference();
    try {
        for (const nativeRank of [0, 1]) {
            const pageRank = 1 - nativeRank;
            const room = `native-browser-${nativeRank}`;
            const page = await context.newPage();
            page.on("pageerror", error => assert.fail(error.message));
            await page.goto(`${ORIGIN}/index.html`);
            const peer = startPeer(path.resolve(peerBinary), nativeRank, address, room);
            const [result, out] = await Promise.all([
                page.evaluate(node, { address, room, rank: pageRank, mode: "webrtc", sim: SIM }),
                peer.done,
            ]);
            const label = `native rank ${nativeRank}`;
            assert.deepEqual(result.state, want[pageRank], `page state, ${label}`);
            assert.deepEqual(result.sums, [[0, 100000, bigChecksum(0)], [1, 100000, bigChecksum(1)]], `page sums, ${label}`);
            assert.ok(result.direct, `the page used no data channel, ${label}: ${JSON.stringify(result)}\n${out}`);
            const final = /FINAL (\d+) ([0-9a-f]{16}) ([0-9a-f]{16})/.exec(out);
            assert.ok(final, `no FINAL line: ${out}`);
            assert.deepEqual(final.slice(1), [String(nativeRank), bits(want[nativeRank].x), bits(want[nativeRank].v)], `native state, ${label}\n${out}`);
            assert.ok(/BIG true/.test(out), `the large message of the page did not arrive whole, ${label}\n${out}`);
            assert.ok(/DIRECT true/.test(out), `the native peer used no data channel, ${label}\n${out}`);
            await page.close();
            console.log(`native to browser ok, native rank ${nativeRank}`);
        }
    } finally {
        await browser.close();
        relay.removeAllListeners("exit");
        relay.kill();
    }
}

setTimeout(() => {
    console.error("native-browser: timeout");
    process.exit(1);
}, 180000).unref();

main(process.argv[2], process.argv[3], process.argv[4]).catch(error => {
    console.error(error);
    process.exit(1);
});
