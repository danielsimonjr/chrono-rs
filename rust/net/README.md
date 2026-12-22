# chrono_net: native WebRTC link

`chrono_net` gives a native Rust process the same WebRTC transport that a
browser page has. `WebRtcLink` implements `chrono_rs::net::Link`. A native
process and a browser page can be members of one network group.

The main crate `chrono_rs` has no third-party package. This crate is a
separate package and a separate Cargo workspace, so the WebRTC code and its
packages stay out of `chrono_rs`.

```rust
use chrono_net::{WebRtcConfig, WebRtcLink};
use chrono_rs::net::{Config, Runner};

let link = WebRtcLink::connect("127.0.0.1:8765", "room", 0, WebRtcConfig::default())?;
let mut runner = Runner::new(link, Config::new(0, vec![0, 1])).unwrap();
let round = runner.all_gather(b"packet", std::time::Duration::from_secs(30))?;
```

## WebRTC crate choice

The crate uses `str0m` 0.26.0, pinned as `=0.26.0`, with
`default-features = false` and `features = ["rust-crypto"]`.

| Fact | str0m 0.26.0 | webrtc (webrtc-rs) 0.21.5 |
| --- | --- | --- |
| Release | 2026-11-22 (0.26.x line, releases every 2 to 6 weeks) | 2026-12-22 (0.21.x line, and a 0.17.x line that still gets releases) |
| Repository state | pushed 2026-12-19, 61 open issues, 691 stars | pushed 2026-12-22, 6 open issues, 5212 stars |
| Licence | MIT OR Apache-2.0 | MIT/Apache-2.0 |
| Style | sans-IO: the caller gives datagrams and a clock and takes datagrams and events | async API on top of the sans-IO crate `rtc` |
| Runtime | none | tokio (default) or smol |
| Crypto backend | feature per backend: `aws-lc-rs` (default), `rust-crypto`, `openssl`, `wincrypto`, `apple-crypto` | feature per backend: `crypto-ring` (default) or `crypto-aws-lc-rs` |
| DTLS and SCTP | `dimpl` and `sctp-proto`, both Rust | in the `rtc` crates |
| Data channel options | `ChannelConfig` with `ordered` and `Reliability::{Reliable, MaxRetransmits, MaxPacketLifetime}` | not compared in detail |
| Back-pressure | `Channel::buffered_amount()`, a low threshold and `Event::ChannelBufferedAmountLow` | not compared in detail |
| Message size | 256 KiB for received messages, set with `set_sctp_max_message_size` | not compared in detail |
| Host candidates | the caller adds them. `Candidate::host` accepts loopback addresses and refuses link-local, multicast, broadcast and unspecified addresses | not compared in detail |
| STUN | none built in: "no built-in discovery of ... NATed addresses via a STUN server" | not checked |
| Rust version | 1.89, edition 2024 | not set |

Sources: `https://crates.io/api/v1/crates/str0m` and `.../webrtc` (versions,
dates, features, dependencies), the source of `str0m` 0.26.0 (`Cargo.toml`,
`src/lib.rs`, `src/channel.rs`, `src/config.rs`, `src/sctp/mod.rs`, `README.md`),
the source of `is` 0.12.1 (`src/candidate.rs`), and the GitHub API of
`algesten/str0m` and `webrtc-rs/webrtc` (issues, stars, push dates). The
`webrtc` column holds only what crates.io and GitHub report (release,
state, licence, runtime, crypto features, Rust version). The rows that say
"not compared in detail" or "not checked" were not read in its source.

Reasons:

- The `Link` trait is sans-IO and synchronous (`poll` with a timeout). A
  sans-IO library fits it with one I/O thread. The `webrtc` crate would add
  an async runtime to a crate that has none.
- Both libraries are maintained and carry permissive licences. `str0m` has
  tests for the exact features this link needs: unordered channels with
  `MaxRetransmits`, buffered amount with a low threshold, and a message size
  limit.
- `str0m` needs no system library and no build step outside Cargo.
  `default-features = false` removes the example server (`rouille`,
  `rustls`). The feature `rust-crypto` uses the RustCrypto packages for the
  DTLS ciphers, hashes and key exchange. `openssl` needs OpenSSL, and
  `wincrypto` and `apple-crypto` work on one platform only.
- `str0m` builds one C package even with `rust-crypto`: `dimpl` enables the
  certificate generator `rcgen`, and that generator uses `aws-lc-sys`
  (vendored C, with prebuilt assembler objects on Windows). It needs a C
  compiler, which the Rust toolchain on Windows (MSVC) and `ubuntu-latest`
  provide. It needs no installed library. No backend of `str0m` 0.26.0 builds
  without C code. The tests ran on Windows (MSVC). The CI job `net` on
  `ubuntu-latest` builds the same set of packages.
- Known issue that the link avoids: `Rtc::is_connected()` needs SRTP
  (str0m issue 1146). The link reports a peer up when both data channel
  open events arrive.

## How a pair is set up

The relay (`chrono_rs::net::relay`) carries the signalling as `SIGNAL`
messages. The format is JSON and equals the format of `createWebRtcLink`
in `rust/web/chrono-net.mjs`:

- `{"k":"offer","sdp":"..."}` and `{"k":"answer","sdp":"..."}`
- `{"k":"ice","c":{"candidate":"candidate:...","sdpMid":null,"sdpMLineIndex":0}}`

The steps for one pair:

1. The relay announces the peer. The link starts a connect timer
   (`connect_timeout`, 10 s).
2. The lower rank creates the connection with two data channels: `reliable`
   (ordered) and `besteffort` (unordered, `maxRetransmits` 0). It sends the
   offer, then its candidates.
3. The higher rank answers and sends its candidates. A candidate that
   arrives before the description waits in a short list.
4. A peer is reported up (`LinkEvent::PeerUp`) when both channels are open.
5. A pair that does not open in time, or that fails later (ICE failure, a
   closed channel, an error), uses the relay. The caller sees `PeerDown`,
   then `PeerUp`. `Observer::direct` is false for this peer.
6. A relay data frame from a peer that is still connecting means that the
   peer has no data channels. This side uses the relay for that peer too.
   Relay data frames from a peer in the direct mode are delivered as well.

With `fallback = false` a failed pair ends the peer and no frame goes
through the relay.

## Queues and limits

`send` never blocks. It checks the frame, puts it in the queue of the peer
and returns. The I/O thread writes the queue to the channel.

| Setting | Default | Rule |
| --- | --- | --- |
| `max_frame` | 16 KiB | `send` returns `TooLarge` above it. A larger incoming frame is dropped. The node splits its messages to this size. |
| `max_queued` | 1 MiB | Bytes per peer and per channel. A reliable frame that does not fit ends the peer: `send` returns `Closed` and `poll` reports `PeerDown`. A best-effort frame that does not fit is dropped. |
| `max_buffered` | 1 MiB | The I/O thread writes into a channel only while its buffered amount stays below this limit. The rest waits in the queue. A best-effort frame that finds the channel full is dropped. The low-water mark is half of it. |
| `max_inbox` | 4096 | Frames that wait for `poll`. A best-effort frame beyond it is dropped. A reliable frame beyond it ends the peer. |
| `connect_timeout` | 10 s | Time for both channels to open. |
| `io_tick` | 2 ms | The longest wait of the I/O thread. A frame in a queue waits at most this long. |

`Observer::stats` counts the frames per path (`direct_in`, `relay_in`, ...),
the fallbacks, the dropped frames and the ended peers.
`Observer::last_failure` gives the reason of the last failed pair.

## Addresses and defaults

- The UDP socket binds to `127.0.0.1:0`. A link on another interface sets
  `bind`. `0.0.0.0` is valid only with `advertise`, which lists the
  addresses that go into the candidates.
- Only host candidates are offered. `stun_servers` is empty. The link makes
  no connection to a public STUN or TURN server unless the settings name one.
- With `stun_servers = ["host:port"]` the link sends one STUN binding
  request to each server when it starts, from its own socket. The answer
  becomes a server-reflexive candidate. TURN is not supported.
- Two links on one machine use loopback candidates. Chrome gathers host
  candidates for its own interfaces, so a native peer and a page on one
  machine can need `bind` set to an address of a real interface. The test
  script reads `CHRONO_NET_PEER_BIND` for this.

## Threads and shutdown

One I/O thread per link owns the UDP socket, the relay client and every
connection. The relay client has its own reader thread. Dropping the link
stops the I/O thread, sends the closing datagrams, closes the socket and
the relay connection, and joins both threads. A relay connection that ends
closes the link: `poll` reports `PeerDown` for every peer and then returns
`Closed`.

## Tests

All commands run in `rust/net`. Every command takes `--locked`.

```sh
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps
cargo test --locked
```

The tests in `tests/webrtc.rs`:

- two links run the shared two-node simulation (`rust/tests/common/net_two_node.rs`)
  and reach the states of the run without a transport, with the data
  channels open and no frame through the relay;
- a message of 100000 bytes goes through `all_gather`;
- a best-effort topic arrives on the unordered channel;
- a pair that cannot connect (an address that nobody can reach) uses the
  relay and still reaches the same states;
- queues and frame size are bounded; a dropped link leaves no thread and
  no socket.

The native to browser test needs Node.js, Playwright and Chrome (the same
as `rust/tests/net-browser.cjs`):

```sh
cargo build --locked --example net_peer
cargo build --locked --example net_relay --manifest-path ../Cargo.toml
cargo build --locked --lib --target wasm32-unknown-unknown --manifest-path ../Cargo.toml
# copy chrono.mjs, chrono-net.mjs, loads.mjs, image.mjs and chrono_rs.wasm into one folder, then:
CHROMIUM_PATH=/path/to/chrome node tests/native-browser.cjs FOLDER RELAY_BINARY target/debug/examples/net_peer
```

The script runs the native peer as rank 0 and then as rank 1 against one
Chrome page. Both sides must reach the states of the run without a
transport and must use data channels.

## ROS 2

A ROS 2 robot talks DDS. It does not talk WebRTC. To exchange topics with
this port, a real robot needs a WebRTC peer on its side. That peer joins the
relay room as a member and carries the topic frames of `chrono_rs::net`.
