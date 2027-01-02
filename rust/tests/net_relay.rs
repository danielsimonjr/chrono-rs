//! RFC 6455 framing, the relay and groups over the relay (native only).
use chrono_rs::net::relay::*;
use chrono_rs::net::websocket as ws;
use chrono_rs::net::websocket::{Incoming, Reader, Role, WsError};
use chrono_rs::net::*;
use std::io::{Cursor, Read, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};

fn hex(s: &str) -> Vec<u8> {
    let s: String = s.split_whitespace().collect();
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn text(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn sha1_and_base64_match_the_published_vectors() {
    assert_eq!(
        text(&ws::sha1(b"")),
        "da39a3ee5e6b4b0d3255bfef95601890afd80709"
    );
    assert_eq!(
        text(&ws::sha1(b"abc")),
        "a9993e364706816aba3e25717850c26c9cd0d89d"
    );
    assert_eq!(
        text(&ws::sha1(
            b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"
        )),
        "84983e441c3bd26ebaae4aa1f95129e5e54670f1"
    );
    // The padding rules at 55, 56, 63, 64 and 65 bytes.
    assert_eq!(
        text(&ws::sha1(&[b'a'; 1_000_000])),
        "34aa973cd4c4daa4f61eeb2bdbad27316534016f"
    );
    for n in [55usize, 56, 63, 64, 65] {
        assert_eq!(ws::sha1(&vec![b'x'; n]).len(), 20);
    }
    for (plain, coded) in [
        ("", ""),
        ("f", "Zg=="),
        ("fo", "Zm8="),
        ("foo", "Zm9v"),
        ("foob", "Zm9vYg=="),
        ("fooba", "Zm9vYmE="),
        ("foobar", "Zm9vYmFy"),
    ] {
        assert_eq!(ws::base64_encode(plain.as_bytes()), coded);
        assert_eq!(ws::base64_decode(coded).unwrap(), plain.as_bytes());
    }
    for bad in ["Z", "Zg=", "Zg=a", "=Zg=", "Zm9v!A==", "Zg==Zg=="] {
        assert!(ws::base64_decode(bad).is_none(), "{bad}");
    }
    // RFC 6455 section 1.3.
    assert_eq!(
        ws::accept_key("dGhlIHNhbXBsZSBub25jZQ=="),
        "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
    );
}

fn read(bytes: &[u8], role: Role, max: usize) -> Result<ws::Frame, WsError> {
    ws::read_frame(&mut Cursor::new(bytes.to_vec()), role, max)
}

#[test]
fn frames_of_the_rfc_examples_are_read_and_written() {
    // Unmasked text frame: a server frame.
    let f = read(&hex("81 05 48 65 6c 6c 6f"), Role::Client, 100).unwrap();
    assert_eq!(
        (f.fin, f.opcode, f.payload.as_slice()),
        (true, 1, &b"Hello"[..])
    );
    // Masked text frame: a client frame.
    let f = read(&hex("81 85 37 fa 21 3d 7f 9f 4d 51 58"), Role::Server, 100).unwrap();
    assert_eq!(f.payload, b"Hello");
    // The writer gives the same bytes.
    let mut out = Vec::new();
    ws::write_frame(
        &mut out,
        ws::OP_TEXT,
        b"Hello",
        Some([0x37, 0xfa, 0x21, 0x3d]),
    )
    .unwrap();
    assert_eq!(out, hex("81 85 37 fa 21 3d 7f 9f 4d 51 58"));
    out.clear();
    ws::write_frame(&mut out, ws::OP_PING, b"Hello", None).unwrap();
    assert_eq!(out, hex("89 05 48 65 6c 6c 6f"));
    // Lengths of 126 and 65536 use the longer forms.
    out.clear();
    ws::write_frame(&mut out, ws::OP_BINARY, &[7; 256], None).unwrap();
    assert_eq!(&out[..4], &hex("82 7e 01 00")[..]);
    let f = read(&out, Role::Client, 1000).unwrap();
    assert_eq!(f.payload.len(), 256);
    out.clear();
    ws::write_frame(&mut out, ws::OP_BINARY, &vec![1; 65536], Some([1, 2, 3, 4])).unwrap();
    assert_eq!(&out[..10], &hex("82 ff 00 00 00 00 00 01 00 00")[..]);
    assert_eq!(
        read(&out, Role::Server, 70_000).unwrap().payload,
        vec![1; 65536]
    );
    out.clear();
    ws::write_frame(&mut out, ws::OP_BINARY, &[9; 125], None).unwrap();
    assert_eq!(out[1], 125);
    out.clear();
    ws::write_frame(&mut out, ws::OP_BINARY, &[9; 126], None).unwrap();
    assert_eq!(&out[1..4], &hex("7e 00 7e")[..]);
}

#[test]
fn frames_that_a_peer_must_not_send_are_refused() {
    let protocol = |r: Result<ws::Frame, WsError>| matches!(r, Err(WsError::Protocol(_)));
    // Unmasked frame to a server, masked frame to a client.
    assert!(protocol(read(
        &hex("81 05 48 65 6c 6c 6f"),
        Role::Server,
        100
    )));
    assert!(protocol(read(
        &hex("81 85 37 fa 21 3d 7f 9f 4d 51 58"),
        Role::Client,
        100
    )));
    // Reserved bits 1 to 3.
    for first in [0xc1, 0xa1, 0x91] {
        assert!(protocol(read(&[first, 0], Role::Client, 100)));
    }
    // Reserved opcodes 3 to 7 and 11 to 15.
    for opcode in (3..8).chain(11..16) {
        assert!(
            protocol(read(&[0x80 | opcode, 0], Role::Client, 100)),
            "{opcode}"
        );
    }
    // A control frame that is fragmented or longer than 125 bytes.
    assert!(protocol(read(&hex("09 00"), Role::Client, 1000)));
    let mut long = hex("89 7e 00 7e");
    long.extend([0; 126]);
    assert!(protocol(read(&long, Role::Client, 1000)));
    // A length in the long form that fits the short form.
    assert!(protocol(read(
        &hex("82 7e 00 05 01 02 03 04 05"),
        Role::Client,
        1000
    )));
    assert!(protocol(read(
        &hex("82 7f 00 00 00 00 00 00 01 00"),
        Role::Client,
        1000
    )));
    // The top bit of a 64-bit length.
    assert!(protocol(read(
        &hex("82 7f 80 00 00 00 00 00 00 00"),
        Role::Client,
        1000
    )));
    // A frame beyond the limit fails before the payload is read.
    assert_eq!(
        read(&hex("82 7f 00 00 00 00 7f ff ff ff"), Role::Client, 1000),
        Err(WsError::TooLarge)
    );
    // A frame that stops early.
    assert_eq!(
        read(&hex("82 05 01 02"), Role::Client, 1000),
        Err(WsError::Closed)
    );
    assert_eq!(read(&[], Role::Client, 1000), Err(WsError::Closed));
}

fn messages(role: Role, bytes: &str, max: usize) -> Vec<Result<Incoming, WsError>> {
    let mut cursor = Cursor::new(hex(bytes));
    let mut reader = Reader::new(role, max);
    let mut out = Vec::new();
    loop {
        let item = reader.next(&mut cursor);
        let stop = item.is_err();
        out.push(item);
        if stop {
            return out;
        }
    }
}

#[test]
fn a_reader_joins_fragments_and_answers_in_between() {
    // "Hel" "lo" with a ping between the fragments.
    let got = messages(Role::Client, "01 03 48 65 6c 89 00 80 02 6c 6f", 100);
    assert_eq!(got[0], Ok(Incoming::Ping(vec![])));
    assert_eq!(got[1], Ok(Incoming::Text("Hello".into())));
    assert_eq!(got[2], Err(WsError::Closed));
    // Binary, in three parts.
    let got = messages(Role::Client, "02 01 01 00 01 02 80 01 03", 100);
    assert_eq!(got[0], Ok(Incoming::Binary(vec![1, 2, 3])));
    // Close with a status, and close without one.
    let got = messages(Role::Client, "88 02 03 e8 88 00 88 01 03", 100);
    assert_eq!(got[0], Ok(Incoming::Close(Some(1000))));
    assert_eq!(got[1], Ok(Incoming::Close(None)));
    assert!(matches!(got[2], Err(WsError::Protocol(_))));
    // A continuation without a start, a data frame inside a message.
    assert!(matches!(
        messages(Role::Client, "80 01 00", 100)[0],
        Err(WsError::Protocol(_))
    ));
    assert!(matches!(
        messages(Role::Client, "01 01 00 02 01 00", 100)[0],
        Err(WsError::Protocol(_))
    ));
    // Text that is not UTF-8, also when split inside a character.
    assert_eq!(
        messages(Role::Client, "81 02 c3 28", 100)[0],
        Err(WsError::Utf8)
    );
    assert_eq!(
        messages(Role::Client, "01 01 c3 80 01 28", 100)[0],
        Err(WsError::Utf8)
    );
    assert_eq!(
        messages(Role::Client, "01 01 e2 00 01 80 80 01 82", 100)[0],
        Ok(Incoming::Text("\u{2002}".into()))
    );
    // The sum of the fragments counts against the limit.
    assert_eq!(
        messages(Role::Client, "02 03 01 02 03 80 03 04 05 06", 5)[0],
        Err(WsError::TooLarge)
    );
}

struct Duplex {
    input: Cursor<Vec<u8>>,
    output: Vec<u8>,
}

impl Read for Duplex {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.input.read(buf)
    }
}

impl Write for Duplex {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.output.write(buf)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn request(extra: &str, key: &str, version: &str) -> String {
    format!(
        "GET /room HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: keep-alive, Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: {version}\r\n{extra}\r\n"
    )
}

fn handshake(request: &str, origins: &[&str]) -> (Result<ws::Request, WsError>, String) {
    let mut d = Duplex {
        input: Cursor::new(request.as_bytes().to_vec()),
        output: Vec::new(),
    };
    let origins: Vec<String> = origins.iter().map(|s| s.to_string()).collect();
    let result = ws::accept(&mut d, &origins);
    (result, String::from_utf8(d.output).unwrap())
}

#[test]
fn the_opening_handshake_is_checked() {
    let key = "dGhlIHNhbXBsZSBub25jZQ==";
    let (r, answer) = handshake(&request("", key, "13"), &[]);
    assert_eq!(
        r.unwrap(),
        ws::Request {
            path: "/room".into(),
            origin: None
        }
    );
    assert!(answer.starts_with("HTTP/1.1 101 "));
    assert!(answer.contains("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"));
    // Version, key and upgrade headers.
    let (r, answer) = handshake(&request("", key, "8"), &[]);
    assert!(r.is_err() && answer.starts_with("HTTP/1.1 426 "));
    for bad in ["", "abc", "dGhlIHNhbXBsZQ=="] {
        let (r, answer) = handshake(&request("", bad, "13"), &[]);
        assert!(r.is_err() && answer.starts_with("HTTP/1.1 400 "), "{bad}");
    }
    let plain = "GET / HTTP/1.1\r\nHost: x\r\n\r\n";
    let (r, answer) = handshake(plain, &[]);
    assert!(r.is_err() && answer.starts_with("HTTP/1.1 400 "));
    let (r, _) = handshake("POST / HTTP/1.1\r\n\r\n", &[]);
    assert!(r.is_err());
    // A header section that never ends, and one that is too large.
    let (r, _) = handshake("GET / HTTP/1.1\r\nHost: x\r\n", &[]);
    assert_eq!(r, Err(WsError::Closed));
    let (r, _) = handshake(
        &format!("GET / HTTP/1.1\r\nX: {}\r\n\r\n", "a".repeat(9000)),
        &[],
    );
    assert_eq!(r, Err(WsError::Handshake("header too large")));
    // A browser must be on the list. A client without Origin is accepted.
    let with_origin = request("Origin: http://evil.example\r\n", key, "13");
    let (r, answer) = handshake(&with_origin, &["http://localhost:8080"]);
    assert!(r.is_err() && answer.starts_with("HTTP/1.1 403 "));
    let (r, _) = handshake(&with_origin, &["http://evil.example"]);
    assert_eq!(r.unwrap().origin.as_deref(), Some("http://evil.example"));
    let (r, _) = handshake(&with_origin, &["*"]);
    assert!(r.is_ok());
    let (r, _) = handshake(&with_origin, &[]);
    assert!(r.is_err());
}

fn wait<T>(what: &str, mut step: impl FnMut() -> Option<T>) -> T {
    let end = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(v) = step() {
            return v;
        }
        assert!(Instant::now() < end, "timeout: {what}");
    }
}

fn next(client: &RelayClient, what: &str) -> RelayEvent {
    wait(what, || client.poll(Duration::from_millis(20)))
}

fn start(config: impl FnOnce(&mut RelayConfig)) -> Relay {
    let mut c = RelayConfig::default();
    config(&mut c);
    Relay::start(c).unwrap()
}

fn connect(relay: &Relay, room: &str, rank: PeerId) -> RelayClient {
    RelayClient::connect(relay.addr(), room, rank, 1 << 20, Duration::from_secs(5)).unwrap()
}

#[test]
fn the_relay_binds_to_the_loopback_address_by_default() {
    assert!(RelayConfig::default().bind.ip().is_loopback());
    let relay = start(|_| {});
    assert!(relay.addr().ip().is_loopback());
    assert_ne!(relay.addr().port(), 0);
}

#[test]
fn clients_of_one_room_see_each_other_and_exchange_data() {
    let relay = start(|_| {});
    let a = connect(&relay, "r", 0);
    let b = connect(&relay, "r", 1);
    assert_eq!(next(&a, "a sees b"), RelayEvent::PeerUp(1));
    assert_eq!(next(&b, "b sees a"), RelayEvent::PeerUp(0));
    // Another room is separate.
    let other = connect(&relay, "other", 0);
    a.send_data(1, Channel::Reliable, b"one").unwrap();
    a.send_data(ALL, Channel::BestEffort, b"all").unwrap();
    a.send_signal(1, b"offer").unwrap();
    assert_eq!(
        next(&b, "data"),
        RelayEvent::Data {
            from: 0,
            channel: Channel::Reliable,
            bytes: b"one".to_vec()
        }
    );
    assert_eq!(
        next(&b, "broadcast"),
        RelayEvent::Data {
            from: 0,
            channel: Channel::BestEffort,
            bytes: b"all".to_vec()
        }
    );
    assert_eq!(
        next(&b, "signal"),
        RelayEvent::Signal {
            from: 0,
            bytes: b"offer".to_vec()
        }
    );
    assert!(other.poll(Duration::from_millis(50)).is_none());
    // Data to a rank that is not there is dropped, not an error.
    a.send_data(7, Channel::Reliable, b"nobody").unwrap();
    b.send_data(0, Channel::Reliable, b"back").unwrap();
    assert_eq!(
        next(&a, "back"),
        RelayEvent::Data {
            from: 1,
            channel: Channel::Reliable,
            bytes: b"back".to_vec()
        }
    );
    // A client that leaves is announced.
    drop(b);
    assert_eq!(next(&a, "b leaves"), RelayEvent::PeerDown(1));
    // The rank can be taken again.
    let b = connect(&relay, "r", 1);
    assert_eq!(next(&a, "b returns"), RelayEvent::PeerUp(1));
    drop(b);
    wait("room cleaned", || (relay.clients() == 2).then_some(()));
    assert!(relay.stats().forwarded >= 4);
}

fn raw(relay: &Relay) -> (TcpStream, Reader) {
    let mut stream = TcpStream::connect(relay.addr()).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    ws::connect(&mut stream, "relay", "/").unwrap();
    (stream, Reader::new(Role::Client, 1 << 20))
}

fn send(stream: &mut TcpStream, opcode: u8, payload: &[u8]) {
    ws::write_frame(stream, opcode, payload, Some([9, 8, 7, 6])).unwrap();
}

fn hello(rank: u32, room: &str) -> Vec<u8> {
    let mut m = vec![HELLO];
    m.extend(rank.to_le_bytes());
    m.extend(room.as_bytes());
    m
}

// The relay ends the connection: a close frame or the end of the stream.
fn ends(stream: &mut TcpStream, reader: &mut Reader) -> bool {
    let end = Instant::now() + Duration::from_secs(5);
    while Instant::now() < end {
        match reader.next(stream) {
            Ok(Incoming::Close(_)) | Err(WsError::Closed | WsError::Io(_)) => return true,
            Ok(_) | Err(WsError::Idle) => {}
            Err(_) => return true,
        }
    }
    false
}

#[test]
fn the_relay_ends_a_connection_that_sends_what_it_must_not() {
    let relay = start(|c| {
        c.max_message = 1000;
        c.allowed_origins = vec!["http://localhost:8080".into()];
    });
    // Data before the greeting.
    let (mut s, mut r) = raw(&relay);
    send(&mut s, ws::OP_BINARY, &[DATA, 0, 0, 0, 0, 0, 1]);
    assert!(ends(&mut s, &mut r));
    // Bad greetings: short, room names, the broadcast rank.
    for message in [
        vec![HELLO, 1],
        hello(1, ""),
        hello(1, "bad room"),
        hello(1, "a/b"),
        hello(1, &"r".repeat(65)),
        hello(ALL, "r"),
        vec![HELLO, 1, 0, 0, 0, 0xff, 0xfe],
        vec![0x55],
        vec![],
    ] {
        let (mut s, mut r) = raw(&relay);
        send(&mut s, ws::OP_BINARY, &message);
        assert!(ends(&mut s, &mut r), "{message:?}");
    }
    // A second greeting, an unknown channel, a signal to everybody.
    let (mut s, mut r) = raw(&relay);
    send(&mut s, ws::OP_BINARY, &hello(5, "m"));
    send(&mut s, ws::OP_BINARY, &hello(6, "m"));
    assert!(ends(&mut s, &mut r));
    for (i, message) in [
        vec![DATA, 0, 0, 0, 0, 2],
        vec![SIGNAL, 0xff, 0xff, 0xff, 0xff],
        vec![DATA, 1],
        vec![SIGNAL],
    ]
    .into_iter()
    .enumerate()
    {
        let (mut s, mut r) = raw(&relay);
        send(&mut s, ws::OP_BINARY, &hello(10 + i as u32, "n"));
        send(&mut s, ws::OP_BINARY, &message);
        assert!(ends(&mut s, &mut r), "{message:?}");
    }
    // A rank that is in use.
    let first = connect(&relay, "dup", 3);
    // connect() returns before the relay takes the greeting. Another peer sees rank 3 when it is in the room.
    let watcher = connect(&relay, "dup", 4);
    assert_eq!(next(&watcher, "rank 3"), RelayEvent::PeerUp(3));
    let (mut s, mut r) = raw(&relay);
    send(&mut s, ws::OP_BINARY, &hello(3, "dup"));
    assert!(ends(&mut s, &mut r));
    assert_eq!(first.rank(), 3);
    // A message above the limit, a text message, an unmasked frame.
    let (mut s, mut r) = raw(&relay);
    send(&mut s, ws::OP_BINARY, &vec![0x90; 1001]);
    assert!(ends(&mut s, &mut r));
    let (mut s, mut r) = raw(&relay);
    send(&mut s, ws::OP_TEXT, b"{}");
    assert!(ends(&mut s, &mut r));
    let (mut s, mut r) = raw(&relay);
    ws::write_frame(&mut s, ws::OP_BINARY, &hello(1, "u"), None).unwrap();
    assert!(ends(&mut s, &mut r));
    // Plain HTTP and a browser that is not on the list.
    let mut http = TcpStream::connect(relay.addr()).unwrap();
    http.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    http.write_all(b"GET / HTTP/1.1\r\nHost: x\r\n\r\n")
        .unwrap();
    let mut answer = String::new();
    let _ = http.read_to_string(&mut answer);
    assert!(answer.starts_with("HTTP/1.1 400"), "{answer}");
    let mut http = TcpStream::connect(relay.addr()).unwrap();
    http.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    http.write_all(
        request(
            "Origin: http://evil.example\r\n",
            "dGhlIHNhbXBsZSBub25jZQ==",
            "13",
        )
        .as_bytes(),
    )
    .unwrap();
    let mut answer = String::new();
    let _ = http.read_to_string(&mut answer);
    assert!(answer.starts_with("HTTP/1.1 403"), "{answer}");
    let mut http = TcpStream::connect(relay.addr()).unwrap();
    http.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    http.write_all(
        request(
            "Origin: http://localhost:8080\r\n",
            "dGhlIHNhbXBsZSBub25jZQ==",
            "13",
        )
        .as_bytes(),
    )
    .unwrap();
    let mut answer = vec![0u8; 12];
    http.read_exact(&mut answer).unwrap();
    assert_eq!(&answer, b"HTTP/1.1 101");
    let stats = relay.stats();
    assert!(stats.malformed >= 10 && stats.rejected >= 2, "{stats:?}");
    // The relay still serves.
    let ok = connect(&relay, "fine", 0);
    drop(ok);
}

#[test]
fn the_relay_limits_clients_rooms_and_silence() {
    let relay = start(|c| {
        c.max_clients = 2;
        c.max_rooms = 1;
        c.hello_timeout = Duration::from_millis(150);
        c.ping_interval = Duration::from_millis(40);
        c.idle_timeout = Duration::from_millis(300);
    });
    // A client that never greets is dropped.
    let (mut s, mut r) = raw(&relay);
    assert!(ends(&mut s, &mut r));
    // A client that greets and then never answers a ping is dropped.
    let (mut s, mut r) = raw(&relay);
    send(&mut s, ws::OP_BINARY, &hello(1, "room"));
    let started = Instant::now();
    let mut pings = 0;
    loop {
        match r.next(&mut s) {
            Ok(Incoming::Ping(_)) => pings += 1,
            Ok(Incoming::Binary(_)) => {}
            Ok(Incoming::Close(_)) | Err(_) => break,
            Ok(_) => {}
        }
        assert!(started.elapsed() < Duration::from_secs(5), "never closed");
    }
    assert!(pings >= 1);
    // A client that answers the ping stays.
    let keeper = connect(&relay, "room", 2);
    let started = Instant::now();
    while started.elapsed() < Duration::from_millis(800) {
        assert_ne!(
            keeper.poll(Duration::from_millis(20)),
            Some(RelayEvent::Closed),
            "closed a client that answers"
        );
    }
    // The second room is refused: only one room is allowed.
    let (mut s2, mut r2) = raw(&relay);
    send(&mut s2, ws::OP_BINARY, &hello(3, "second"));
    let mut error = None;
    while let Ok(item) = r2.next(&mut s2) {
        match item {
            Incoming::Binary(m) if m[0] == ERROR => {
                error = Some(String::from_utf8_lossy(&m[1..]).into_owned())
            }
            Incoming::Close(_) => break,
            _ => {}
        }
    }
    assert_eq!(error.as_deref(), Some("too many rooms"));
    // Two clients are connected: the next TCP connection is refused.
    wait("second client gone", || {
        (relay.clients() == 1).then_some(())
    });
    let (mut s3, _r3) = raw(&relay);
    send(&mut s3, ws::OP_BINARY, &hello(3, "room"));
    let before = relay.stats().rejected;
    let mut extra = TcpStream::connect(relay.addr()).unwrap();
    extra
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let _ = extra.write_all(b"GET / HTTP/1.1\r\n\r\n");
    let mut buf = [0u8; 16];
    assert!(matches!(extra.read(&mut buf), Ok(0) | Err(_)));
    assert!(relay.stats().rejected > before);
}

#[test]
fn a_client_that_does_not_read_is_disconnected_and_best_effort_data_is_dropped() {
    let relay = start(|c| {
        c.queue_frames = 4;
        c.queue_bytes = 256 * 1024;
        c.max_message = 64 * 1024;
    });
    // The slow client greets and then never reads.
    let (mut slow, _r) = raw(&relay);
    send(&mut slow, ws::OP_BINARY, &hello(1, "q"));
    let sender = connect(&relay, "q", 0);
    assert_eq!(next(&sender, "slow client is there"), RelayEvent::PeerUp(1));
    let big = vec![0xabu8; 60 * 1024];
    // Best-effort data to a slow client is dropped and the client stays.
    for _ in 0..1000 {
        sender.send_data(1, Channel::BestEffort, &big).unwrap();
    }
    wait("drops", || (relay.stats().dropped > 0).then_some(()));
    assert_eq!(relay.stats().slow_clients, 0);
    // Reliable data to it ends the connection.
    let mut sent = 0;
    while relay.stats().slow_clients == 0 && sent < 2000 {
        let _ = sender.send_data(1, Channel::Reliable, &big);
        sent += 1;
        if sent % 50 == 0 {
            std::thread::sleep(Duration::from_millis(20));
        }
    }
    wait("slow client", || {
        (relay.stats().slow_clients >= 1).then_some(())
    });
    // The sender is told that the slow client is gone.
    let mut seen = Vec::new();
    for _ in 0..200 {
        match sender.poll(Duration::from_millis(20)) {
            Some(RelayEvent::PeerDown(1)) => return,
            Some(event) => seen.push(event),
            None => {}
        }
    }
    panic!("no PeerDown: {seen:?} {:?}", relay.stats());
}

fn gather_over(
    relay: &Relay,
    room: &str,
    rank: PeerId,
    founders: Vec<PeerId>,
    rounds: usize,
) -> std::thread::JoinHandle<Vec<Round>> {
    let addr = relay.addr();
    let room = room.to_owned();
    std::thread::spawn(move || {
        let link =
            WebSocketLink::connect(addr, &room, rank, 1 << 20, Duration::from_secs(5)).unwrap();
        let mut runner = Runner::new(link, Config::new(rank, founders)).unwrap();
        let mut out = Vec::new();
        for round in 0..rounds {
            let size = 1 + (round * 7919 + rank as usize * 104_729) % 60_000;
            let payload: Vec<u8> = (0..size)
                .map(|i| (i + rank as usize + round) as u8)
                .collect();
            out.push(
                runner
                    .all_gather(&payload, Duration::from_secs(30))
                    .unwrap(),
            );
        }
        out
    })
}

#[test]
fn a_group_agrees_on_every_round_through_the_relay() {
    let relay = start(|_| {});
    let handles: Vec<_> = (0..3)
        .map(|r| gather_over(&relay, "group", r, vec![0, 1, 2], 12))
        .collect();
    let results: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    assert_eq!(results[0], results[1]);
    assert_eq!(results[1], results[2]);
    assert!(results[0].iter().all(|r| r.packets.len() == 3));
    // The same payloads over an in-process hub give the same rounds.
    let hub = LocalHub::new(4096);
    let handles: Vec<_> = (0..3)
        .map(|rank| {
            let link = hub.join(rank).unwrap();
            std::thread::spawn(move || {
                let mut runner = Runner::new(link, Config::new(rank, vec![0, 1, 2])).unwrap();
                (0..12usize)
                    .map(|round| {
                        let size = 1 + (round * 7919 + rank as usize * 104_729) % 60_000;
                        let payload: Vec<u8> = (0..size)
                            .map(|i| (i + rank as usize + round) as u8)
                            .collect();
                        runner
                            .all_gather(&payload, Duration::from_secs(30))
                            .unwrap()
                    })
                    .collect::<Vec<_>>()
            })
        })
        .collect();
    let local: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    assert_eq!(local[0], results[0]);
}

fn masked(opcode: u8, payload: &[u8]) -> Vec<u8> {
    let mut bytes = Vec::new();
    ws::write_frame(&mut bytes, opcode, payload, Some([9, 8, 7, 6])).unwrap();
    bytes
}

#[test]
fn a_frame_that_arrives_in_pieces_is_read() {
    let relay = start(|_| {});
    let (mut stream, mut reader) = raw(&relay);
    // Every cut of the frame: inside the header, the mask and the payload.
    let frame = masked(ws::OP_BINARY, &hello(4, "pieces"));
    for piece in [&frame[..1], &frame[1..4], &frame[4..9], &frame[9..]] {
        stream.write_all(piece).unwrap();
        std::thread::sleep(Duration::from_millis(150));
    }
    let mut peers = vec![PEERS];
    peers.extend(0u32.to_le_bytes());
    assert_eq!(reader.next(&mut stream), Ok(Incoming::Binary(peers)));
    assert_eq!(relay.stats().malformed, 0);
}

#[test]
fn a_frame_that_never_ends_is_given_up() {
    let relay = start(|c| c.idle_timeout = Duration::from_millis(400));
    let frame = masked(ws::OP_BINARY, &[0; 100]);
    // A stop in the middle, and one byte at a time.
    let (mut silent, mut reader) = raw(&relay);
    silent.write_all(&frame[..20]).unwrap();
    assert!(ends(&mut silent, &mut reader));
    let (mut slow, _) = raw(&relay);
    let begin = Instant::now();
    for byte in &frame {
        if slow.write_all(&[*byte]).is_err() {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    assert!(begin.elapsed() < Duration::from_secs(3), "the relay waited");
}

#[test]
fn a_handshake_that_never_ends_is_given_up() {
    let relay = start(|c| c.handshake_timeout = Duration::from_millis(300));
    let mut stream = TcpStream::connect(relay.addr()).unwrap();
    let begin = Instant::now();
    for _ in 0..60 {
        if stream.write_all(b"G").is_err() {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    assert!(begin.elapsed() < Duration::from_secs(2), "the relay waited");
    assert_eq!(relay.stats().rejected, 1);
}

#[test]
fn a_client_with_unread_messages_can_be_dropped() {
    let relay = start(|c| c.queue_frames = 8192);
    let sender = connect(&relay, "full", 0);
    let receiver = connect(&relay, "full", 1);
    assert_eq!(next(&sender, "receiver"), RelayEvent::PeerUp(1));
    // More messages than the client holds: its reader waits for room.
    for _ in 0..3000 {
        sender.send_data(1, Channel::Reliable, &[1]).unwrap();
    }
    wait("forwarded", || {
        (relay.stats().forwarded >= 3000).then_some(())
    });
    std::thread::sleep(Duration::from_millis(200));
    let (done, dropped) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        drop(receiver);
        let _ = done.send(());
    });
    dropped
        .recv_timeout(Duration::from_secs(5))
        .expect("the drop of the client hangs");
}
