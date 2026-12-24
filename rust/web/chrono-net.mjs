// Links for chrono_rs::net nodes. A node (createNetNode in chrono.mjs) is sans-IO:
// a link moves its frames. Every link has one shape, so the code above does not
// change when the link changes:
//
//   link.local                      rank of this node
//   link.attach({ peerUp, peerDown, frame })   the runner gives the callbacks
//   link.send(to, channel, bytes)   channel is "reliable" (ordered) or "bestEffort" (unordered, no retransmit)
//   link.close(peer)                end the connection to one peer
//   link.pump?(timeoutMs)           links that read on request (shared memory)
//   link.shutdown()
//
// Links: MessagePort (postMessage, any page or worker), SharedArrayBuffer rings with
// Atomics (Web Workers that are cross-origin isolated), WebSocket through the relay,
// and WebRTC data channels with the relay as signalling and as fallback.

export const RELAY = { HELLO: 0x80, PEERS: 0x81, UP: 0x82, DOWN: 0x83, ERROR: 0x84, DATA: 0x90, SIGNAL: 0x91, ALL: 0xffffffff };
export const MAX_FRAME = 16 * 1024; // the default frame limit of the node and of a data channel message
const RETRY = new Set([5, 6, 7, 8]); // not admitted, not ready, busy, joining

const now = () => Math.floor(performance.now());

/** Drives a node over a link: moves frames, advances the clock, answers rounds. */
export class NetRunner {
    #waiters = [];
    #timer;
    constructor(node, link, { tickMs = 25 } = {}) {
        this.node = node;
        this.link = link;
        this.events = [];
        link.attach({
            peerUp: peer => {
                node.peerUp(peer, now());
                this.#after();
            },
            peerDown: peer => {
                node.peerDown(peer, now());
                this.#after();
            },
            frame: (from, bytes) => {
                node.frame(from, bytes, now());
                this.#after();
            },
        });
        this.#timer = setInterval(() => {
            node.tick(now());
            this.#after();
        }, tickMs);
    }

    // Send what the node produced, close what it dropped, collect events, wake waiters.
    #after() {
        const { node, link } = this;
        for (let t = node.transmit(); t !== null; t = node.transmit()) {
            try {
                link.send(t.to, t.channel, t.bytes);
            } catch {
                node.peerDown(t.to, now());
            }
        }
        for (let peer = node.nextClose(); peer >= 0; peer = node.nextClose()) link.close(peer);
        for (let e = node.event(); e !== null; e = node.event()) this.events.push(e);
        const waiters = this.#waiters.splice(0);
        for (const wake of waiters) wake();
    }

    #idle(deadline) {
        if (Date.now() > deadline) throw new Error("net: timeout");
        if (this.link.pump) {
            // A link that reads on request: read, advance the clock and give timers a turn.
            this.link.pump(5);
            this.node.tick(now());
            this.#after();
            return new Promise(resolve => setTimeout(resolve, 0));
        }
        return new Promise(resolve => {
            const timer = setTimeout(resolve, 5);
            this.#waiters.push(() => {
                clearTimeout(timer);
                resolve();
            });
        });
    }

    /** Resolves when the node has all packets of the round. Rank order, the same on every node. */
    async allGather(payload, { timeoutMs = 30000 } = {}) {
        const deadline = Date.now() + timeoutMs;
        for (;;) {
            try {
                this.node.startRound(payload);
                this.#after();
                break;
            } catch (error) {
                if (!RETRY.has(error.code)) throw error;
                await this.#idle(deadline);
            }
        }
        for (;;) {
            const round = this.node.round();
            if (round !== null) return round;
            await this.#idle(deadline);
        }
    }

    barrier(options) {
        return this.allGather(new Uint8Array(0), options);
    }

    /** Wait until `ready()` is true, for example until a peer has joined. */
    async until(ready, { timeoutMs = 30000 } = {}) {
        const deadline = Date.now() + timeoutMs;
        while (!ready()) await this.#idle(deadline);
    }

    /** Flush after a call that produces frames (send, publish, subscribe). */
    flush() {
        this.#after();
    }

    shutdown() {
        clearInterval(this.#timer);
        this.link.shutdown();
    }
}

// ---------------------------------------------------------------------------
// MessagePort link: one port to each peer. Works where SharedArrayBuffer does not.

export function createPortLink(rank, ports) {
    let handlers;
    const entries = Object.entries(ports).map(([peer, port]) => [Number(peer), port]);
    return {
        local: rank,
        kind: "port",
        attach(h) {
            handlers = h;
            for (const [peer, port] of entries) {
                port.addEventListener("message", event => {
                    const { b } = event.data;
                    handlers.frame(peer, b instanceof Uint8Array ? b : new Uint8Array(b));
                });
                port.start?.();
            }
            // Peers are up before the first frame can arrive: frames from an unknown peer are refused.
            for (const [peer] of entries) handlers.peerUp(peer);
        },
        send(to, channel, bytes) {
            const port = ports[to];
            if (!port) throw new Error(`net: no port to ${to}`);
            port.postMessage({ c: channel === "bestEffort" ? 1 : 0, b: bytes }, [bytes.buffer]);
        },
        close() {},
        shutdown() {
            for (const [, port] of entries) port.close?.();
        },
    };
}

// ---------------------------------------------------------------------------
// SharedArrayBuffer link: one ring for each ordered pair, one doorbell for each rank.
// Needs a cross-origin isolated page in a browser (see sabAvailable).

export function sabAvailable() {
    return typeof SharedArrayBuffer === "function" && typeof Atomics === "object" && globalThis.crossOriginIsolated !== false;
}

/** Make the shared memory for a group. Pass the result to every worker. */
export function createSabGroup(ranks, { ringBytes = 1 << 20 } = {}) {
    const rings = {};
    for (const a of ranks) for (const b of ranks) if (a !== b) rings[`${a}>${b}`] = new SharedArrayBuffer(16 + ringBytes);
    return { ranks: [...ranks], ringBytes, doorbell: new SharedArrayBuffer(4 * ranks.length), rings };
}

export function createSabLink(group, rank) {
    const { ranks, ringBytes } = group;
    const bell = new Int32Array(group.doorbell);
    const slot = r => ranks.indexOf(r);
    const view = buffer => ({ head: new Int32Array(buffer, 0, 1), tail: new Int32Array(buffer, 4, 1), data: new Uint8Array(buffer, 16, ringBytes) });
    const out = new Map(), inn = new Map();
    for (const peer of ranks) {
        if (peer === rank) continue;
        out.set(peer, view(group.rings[`${rank}>${peer}`]));
        inn.set(peer, view(group.rings[`${peer}>${rank}`]));
    }
    let handlers;
    let seen = Atomics.load(bell, slot(rank));
    const copyIn = (ring, at, bytes) => {
        for (let i = 0; i < bytes.length; i++) ring.data[(at + i) % ringBytes] = bytes[i];
    };
    return {
        local: rank,
        kind: "sab",
        attach(h) {
            handlers = h;
            for (const peer of out.keys()) handlers.peerUp(peer);
        },
        send(to, channel, bytes) {
            const ring = out.get(to);
            if (!ring) throw new Error(`net: no ring to ${to}`);
            const size = 5 + bytes.length;
            if (size > ringBytes) throw new RangeError("net: frame larger than the ring");
            const deadline = Date.now() + 5000;
            for (;;) {
                const head = Atomics.load(ring.head, 0), tail = Atomics.load(ring.tail, 0);
                if (((head - tail) >>> 0) + size <= ringBytes) break;
                // A full ring: best-effort frames are dropped, reliable frames wait.
                if (channel === "bestEffort") return;
                if (Date.now() > deadline) throw new Error("net: ring full");
                try {
                    Atomics.wait(ring.tail, 0, tail, 5);
                } catch {
                    /* the main thread of a page cannot wait */
                }
            }
            const head = Atomics.load(ring.head, 0);
            const header = new Uint8Array(5);
            new DataView(header.buffer).setUint32(0, bytes.length, true);
            header[4] = channel === "bestEffort" ? 1 : 0;
            copyIn(ring, head, header);
            copyIn(ring, head + 5, bytes);
            Atomics.store(ring.head, 0, (head + size) | 0);
            Atomics.add(bell, slot(to), 1);
            Atomics.notify(bell, slot(to));
        },
        /** Read every frame that waits. With nothing waiting, sleep up to `timeoutMs` for a doorbell. */
        pump(timeoutMs = 0) {
            const read = () => {
                let count = 0;
                for (const [peer, ring] of inn) {
                    for (;;) {
                        const head = Atomics.load(ring.head, 0), tail = Atomics.load(ring.tail, 0);
                        if (head === tail) break;
                        const prefix = new Uint8Array(5);
                        for (let i = 0; i < 5; i++) prefix[i] = ring.data[(tail + i) % ringBytes];
                        const length = new DataView(prefix.buffer).getUint32(0, true);
                        const bytes = new Uint8Array(length);
                        for (let i = 0; i < length; i++) bytes[i] = ring.data[(tail + 5 + i) % ringBytes];
                        Atomics.store(ring.tail, 0, (tail + 5 + length) | 0);
                        Atomics.notify(ring.tail, 0);
                        handlers.frame(peer, bytes);
                        count++;
                    }
                }
                return count;
            };
            if (read() > 0 || timeoutMs <= 0) return;
            const bellNow = Atomics.load(bell, slot(rank));
            if (bellNow === seen) {
                try {
                    Atomics.wait(bell, slot(rank), seen, timeoutMs);
                } catch {
                    /* the main thread of a page cannot wait */
                }
            }
            seen = Atomics.load(bell, slot(rank));
            read();
        },
        close() {},
        shutdown() {},
    };
}

// ---------------------------------------------------------------------------
// WebSocket link through the relay (src/net/relay.rs). Also the signalling channel of WebRTC.

export function createWebSocketLink(url, room, rank, { WebSocketImpl = globalThis.WebSocket, maxMessage = 64 * 1024 } = {}) {
    const socket = new WebSocketImpl(url);
    socket.binaryType = "arraybuffer";
    let handlers;
    const early = [];
    const dispatch = message => {
        const view = new DataView(message.buffer, message.byteOffset, message.byteLength);
        switch (message[0]) {
            case RELAY.PEERS:
                for (let i = 0; i < view.getUint32(1, true); i++) handlers.peerUp(view.getUint32(5 + 4 * i, true));
                break;
            case RELAY.UP:
                handlers.peerUp(view.getUint32(1, true));
                break;
            case RELAY.DOWN:
                handlers.peerDown(view.getUint32(1, true));
                break;
            case RELAY.DATA:
                handlers.frame(view.getUint32(1, true), message.slice(6));
                break;
            case RELAY.SIGNAL:
                link.onSignal?.(view.getUint32(1, true), message.slice(5));
                break;
            case RELAY.ERROR:
                link.error = new TextDecoder().decode(message.subarray(1));
                break;
        }
    };
    const link = {
        local: rank,
        kind: "websocket",
        error: null,
        onSignal: null,
        ready: new Promise((resolve, reject) => {
            socket.onopen = () => {
                const room8 = new TextEncoder().encode(room);
                const hello = new Uint8Array(5 + room8.length);
                hello[0] = RELAY.HELLO;
                new DataView(hello.buffer).setUint32(1, rank, true);
                hello.set(room8, 5);
                socket.send(hello);
                resolve();
            };
            socket.onerror = () => reject(new Error("net: WebSocket failed"));
        }),
        attach(h) {
            handlers = h;
            for (const message of early.splice(0)) dispatch(message);
        },
        send(to, channel, bytes) {
            if (bytes.length + 6 > maxMessage) throw new RangeError("net: frame larger than the relay limit");
            const message = new Uint8Array(6 + bytes.length);
            message[0] = RELAY.DATA;
            new DataView(message.buffer).setUint32(1, to, true);
            message[5] = channel === "bestEffort" ? 1 : 0;
            message.set(bytes, 6);
            socket.send(message);
        },
        /** A WebRTC offer, answer or candidate for one peer. */
        signal(to, bytes) {
            const message = new Uint8Array(5 + bytes.length);
            message[0] = RELAY.SIGNAL;
            new DataView(message.buffer).setUint32(1, to, true);
            message.set(bytes, 5);
            socket.send(message);
        },
        close() {},
        shutdown() {
            socket.close();
        },
    };
    socket.onmessage = event => {
        const message = new Uint8Array(event.data);
        if (message.length === 0) return;
        if (handlers) dispatch(message);
        else early.push(message);
    };
    socket.onclose = () => {
        link.closed = true;
    };
    return link;
}

// ---------------------------------------------------------------------------
// WebRTC link. The relay link carries offer, answer and candidates, and carries the
// frames of a peer whose data channels did not open (the fallback). The lower rank
// of a pair makes the offer. Each pair has two data channels: "reliable" (ordered)
// and "besteffort" (unordered, no retransmits). The node splits its messages to
// frames of at most 16 KiB, so no data channel message is larger. Queues are bounded.

export function createWebRtcLink(
    relay,
    rank,
    {
        iceServers = [], // no public STUN or TURN server by default
        RTCPeerConnectionImpl = globalThis.RTCPeerConnection,
        maxBuffered = 1 << 20,
        maxQueued = 1 << 20,
        connectTimeoutMs = 10000,
        fallback = true,
    } = {},
) {
    const peers = new Map();
    const encoder = new TextEncoder(), decoder = new TextDecoder();
    const stats = { dropped: 0, queuedMax: 0, fallbacks: 0 };
    let handlers;
    const signal = (peer, message) => relay.signal(peer, encoder.encode(JSON.stringify(message)));

    function record(peer) {
        let rec = peers.get(peer);
        if (rec) return rec;
        const pc = new RTCPeerConnectionImpl({ iceServers });
        rec = { pc, reliable: null, best: null, up: false, viaRelay: false, queue: [], queued: 0, pending: [], timer: null };
        peers.set(peer, rec);
        pc.onicecandidate = e => e.candidate && signal(peer, { k: "ice", c: e.candidate.toJSON ? e.candidate.toJSON() : e.candidate });
        pc.onconnectionstatechange = () => {
            if (pc.connectionState === "failed" || pc.connectionState === "closed") lost(peer);
        };
        pc.ondatachannel = e => wire(peer, rec, e.channel);
        rec.timer = setTimeout(() => !rec.up && lost(peer), connectTimeoutMs);
        return rec;
    }

    function wire(peer, rec, dc) {
        dc.binaryType = "arraybuffer";
        dc.bufferedAmountLowThreshold = maxBuffered >> 1;
        if (dc.label === "reliable") rec.reliable = dc;
        else rec.best = dc;
        const check = () => {
            if (!rec.up && rec.reliable?.readyState === "open" && rec.best?.readyState === "open") {
                rec.up = true;
                clearTimeout(rec.timer);
                handlers.peerUp(peer);
            }
        };
        dc.onopen = check;
        dc.onclose = () => lost(peer);
        dc.onmessage = e => handlers.frame(peer, new Uint8Array(e.data));
        dc.onbufferedamountlow = () => drain(rec);
        check();
    }

    function drain(rec) {
        while (rec.queue.length > 0 && rec.reliable.readyState === "open" && rec.reliable.bufferedAmount < maxBuffered >> 1) {
            const bytes = rec.queue.shift();
            rec.queued -= bytes.length;
            rec.reliable.send(bytes);
        }
    }

    function lost(peer) {
        const rec = peers.get(peer);
        if (!rec || rec.viaRelay) return;
        const wasUp = rec.up;
        rec.up = false;
        clearTimeout(rec.timer);
        rec.pc.close();
        rec.queue = [];
        rec.queued = 0;
        if (wasUp) handlers.peerDown(peer);
        if (fallback) {
            rec.viaRelay = true;
            stats.fallbacks++;
            handlers.peerUp(peer);
        } else {
            peers.delete(peer);
            if (!wasUp) handlers.peerDown(peer);
        }
    }

    async function start(peer) {
        const rec = record(peer);
        wire(peer, rec, rec.pc.createDataChannel("reliable", { ordered: true }));
        wire(peer, rec, rec.pc.createDataChannel("besteffort", { ordered: false, maxRetransmits: 0 }));
        await rec.pc.setLocalDescription(await rec.pc.createOffer());
        signal(peer, { k: "offer", sdp: rec.pc.localDescription.sdp });
    }

    relay.onSignal = async (from, bytes) => {
        let message;
        try {
            message = JSON.parse(decoder.decode(bytes));
        } catch {
            return;
        }
        const rec = record(from);
        const { pc } = rec;
        if (message.k === "offer") {
            await pc.setRemoteDescription({ type: "offer", sdp: message.sdp });
            for (const c of rec.pending.splice(0)) await pc.addIceCandidate(c);
            await pc.setLocalDescription(await pc.createAnswer());
            signal(from, { k: "answer", sdp: pc.localDescription.sdp });
        } else if (message.k === "answer") {
            await pc.setRemoteDescription({ type: "answer", sdp: message.sdp });
            for (const c of rec.pending.splice(0)) await pc.addIceCandidate(c);
        } else if (message.k === "ice") {
            if (pc.remoteDescription) await pc.addIceCandidate(message.c);
            else rec.pending.push(message.c);
        }
    };

    return {
        local: rank,
        kind: "webrtc",
        stats,
        attach(h) {
            handlers = h;
            relay.attach({
                // The relay announces a peer: connect, and report the peer up when the channels open.
                peerUp: peer => {
                    if (peers.has(peer)) return;
                    try {
                        record(peer); // also starts the connect timeout of the passive side
                        if (rank < peer) start(peer).catch(() => lost(peer));
                    } catch {
                        // No WebRTC in this environment: the relay carries the frames.
                        peers.set(peer, { pc: { close() {} }, up: false, viaRelay: true, queue: [], queued: 0, pending: [], timer: null });
                        stats.fallbacks++;
                        handlers.peerUp(peer);
                    }
                },
                peerDown: peer => {
                    const rec = peers.get(peer);
                    peers.delete(peer);
                    rec?.pc.close();
                    clearTimeout(rec?.timer);
                    handlers.peerDown(peer);
                },
                // A frame that came through the relay (the fallback path).
                frame: (from, bytes) => handlers.frame(from, bytes),
            });
        },
        send(to, channel, bytes) {
            const rec = peers.get(to);
            if (!rec) throw new Error(`net: unknown peer ${to}`);
            if (rec.viaRelay) return relay.send(to, channel, bytes);
            if (bytes.length > MAX_FRAME) throw new RangeError("net: frame larger than a data channel message");
            const dc = channel === "bestEffort" ? rec.best : rec.reliable;
            if (!rec.up || dc?.readyState !== "open") throw new Error("net: data channel is not open");
            const busy = dc.bufferedAmount + bytes.length > maxBuffered;
            if (channel === "bestEffort") {
                if (busy) stats.dropped++;
                else dc.send(bytes);
                return;
            }
            if (rec.queue.length === 0 && !busy) return dc.send(bytes);
            if (rec.queued + bytes.length > maxQueued) throw new Error("net: send queue full");
            rec.queue.push(bytes);
            rec.queued += bytes.length;
            stats.queuedMax = Math.max(stats.queuedMax, rec.queued);
        },
        close(peer) {
            const rec = peers.get(peer);
            peers.delete(peer);
            rec?.pc.close();
            clearTimeout(rec?.timer);
        },
        shutdown() {
            for (const [peer] of peers) this.close(peer);
            relay.shutdown();
        },
        /** True when the peer talks through data channels, false when it uses the relay. */
        direct: peer => peers.get(peer)?.up === true,
    };
}
