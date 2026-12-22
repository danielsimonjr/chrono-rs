//! WebSocket (RFC 6455) for native Rust, with the standard library only: the
//! opening handshake of a client and of a server (with SHA-1 and base64), the
//! frame codec, the reassembly of fragmented messages and the checks that the
//! RFC demands. A browser uses its own WebSocket class and needs none of this.
//!
//! The reader refuses what a peer must not send: an unmasked client frame, a
//! masked server frame, reserved bits, a reserved opcode, a fragmented or
//! long control frame, a length with the top bit set or not in its shortest
//! form, a data frame inside a fragmented message, a continuation without a
//! start, a text message that is not UTF-8 and a message beyond the limit.

use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::io::{self, Read, Write};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub const GUID: &str = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
pub const OP_CONTINUATION: u8 = 0;
pub const OP_TEXT: u8 = 1;
pub const OP_BINARY: u8 = 2;
pub const OP_CLOSE: u8 = 8;
pub const OP_PING: u8 = 9;
pub const OP_PONG: u8 = 10;
const MAX_HEADER: usize = 8192;

#[allow(clippy::needless_range_loop)]
pub fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [
        0x6745_2301,
        0xEFCD_AB89,
        0x98BA_DCFE,
        0x1032_5476,
        0xC3D2_E1F0,
    ];
    let mut msg = data.to_vec();
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend((data.len() as u64 * 8).to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[4 * i],
                chunk[4 * i + 1],
                chunk[4 * i + 2],
                chunk[4 * i + 3],
            ]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let [mut a, mut b, mut c, mut d, mut e] = h;
        for (i, wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | (!b & d), 0x5A82_7999),
                20..=39 => (b ^ c ^ d, 0x6ED9_EBA1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1B_BCDC),
                _ => (b ^ c ^ d, 0xCA62_C1D6u32),
            };
            let t = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(*wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = t;
        }
        for (slot, v) in h.iter_mut().zip([a, b, c, d, e]) {
            *slot = slot.wrapping_add(v);
        }
    }
    let mut out = [0u8; 20];
    for (i, v) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&v.to_be_bytes());
    }
    out
}

const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

pub fn base64_encode(data: &[u8]) -> String {
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for chunk in data.chunks(3) {
        let n = chunk
            .iter()
            .enumerate()
            .fold(0u32, |n, (i, b)| n | u32::from(*b) << (16 - 8 * i));
        for i in 0..4 {
            if i <= chunk.len() {
                out.push(ALPHABET[(n >> (18 - 6 * i) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

pub fn base64_decode(text: &str) -> Option<Vec<u8>> {
    let bytes = text.as_bytes();
    if !bytes.len().is_multiple_of(4) {
        return None;
    }
    let mut out = Vec::with_capacity(bytes.len() / 4 * 3);
    for (index, quad) in bytes.chunks(4).enumerate() {
        let last = index == bytes.len() / 4 - 1;
        let pad = quad.iter().rev().take_while(|b| **b == b'=').count();
        if pad > 2 || (pad > 0 && !last) {
            return None;
        }
        let mut n = 0u32;
        for (i, b) in quad.iter().enumerate() {
            let v = if i >= 4 - pad {
                0
            } else {
                ALPHABET.iter().position(|a| a == b)? as u32
            };
            n = n << 6 | v;
        }
        out.extend(&n.to_be_bytes()[1..4 - pad]);
    }
    Some(out)
}

/// `Sec-WebSocket-Accept` for a `Sec-WebSocket-Key`.
pub fn accept_key(key: &str) -> String {
    base64_encode(&sha1(format!("{key}{GUID}").as_bytes()))
}

/// Unpredictable bytes from the operating system's hash seed, the clock and a counter.
pub fn random_bytes<const N: usize>() -> [u8; N] {
    let mut out = [0u8; N];
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos() as u64);
    for (i, chunk) in out.chunks_mut(8).enumerate() {
        let mut hasher = RandomState::new().build_hasher();
        hasher.write_u64(nanos ^ i as u64);
        chunk.copy_from_slice(&hasher.finish().to_le_bytes()[..chunk.len()]);
    }
    out
}

#[derive(Debug, PartialEq, Eq)]
pub enum WsError {
    Io(io::ErrorKind),
    /// No byte arrived before the read timeout. Nothing was consumed.
    Idle,
    Protocol(&'static str),
    TooLarge,
    Utf8,
    /// The peer closed the stream.
    Closed,
    Handshake(&'static str),
}

impl From<io::Error> for WsError {
    fn from(e: io::Error) -> Self {
        match e.kind() {
            io::ErrorKind::UnexpectedEof => WsError::Closed,
            kind => WsError::Io(kind),
        }
    }
}

/// The role of the end that reads. A server requires masked frames and a
/// client requires unmasked frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Client,
    Server,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Frame {
    pub fin: bool,
    pub opcode: u8,
    pub payload: Vec<u8>,
}

fn is_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
    )
}

// Fill `buf`. A read timeout of the stream ends the wait only after `end`, because the bytes of
// one frame can arrive with pauses. Without `end` the first read timeout is an error.
fn fill<R: Read>(r: &mut R, buf: &mut [u8], end: Option<Instant>) -> Result<(), WsError> {
    let mut at = 0;
    while at < buf.len() {
        match r.read(&mut buf[at..]) {
            Ok(0) => return Err(WsError::Closed),
            Ok(n) => at += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) if is_timeout(&e) && end.is_some() => {}
            Err(e) => return Err(e.into()),
        }
        if at < buf.len() && end.is_some_and(|end| Instant::now() >= end) {
            return Err(WsError::Io(io::ErrorKind::TimedOut));
        }
    }
    Ok(())
}

/// One frame. A frame beyond `max_payload` bytes is refused before its payload is read.
pub fn read_frame<R: Read>(r: &mut R, role: Role, max_payload: usize) -> Result<Frame, WsError> {
    read_frame_within(r, role, max_payload, None)
}

fn read_frame_within<R: Read>(
    r: &mut R,
    role: Role,
    max_payload: usize,
    limit: Option<Duration>,
) -> Result<Frame, WsError> {
    let mut head = [0u8; 2];
    match r.read(&mut head[..1]) {
        Ok(0) => return Err(WsError::Closed),
        Ok(_) => {}
        Err(e) if is_timeout(&e) || e.kind() == io::ErrorKind::Interrupted => {
            return Err(WsError::Idle)
        }
        Err(e) => return Err(e.into()),
    }
    // The time starts with the first byte of the frame.
    let end = limit.map(|limit| Instant::now() + limit);
    fill(r, &mut head[1..], end)?;
    let (fin, rsv, opcode) = (head[0] & 0x80 != 0, head[0] & 0x70, head[0] & 0x0f);
    let masked = head[1] & 0x80 != 0;
    if rsv != 0 {
        return Err(WsError::Protocol("reserved bits"));
    }
    if !matches!(opcode, 0..=2 | 8..=10) {
        return Err(WsError::Protocol("reserved opcode"));
    }
    if masked != (role == Role::Server) {
        return Err(WsError::Protocol(if masked {
            "masked server frame"
        } else {
            "unmasked client frame"
        }));
    }
    let len = match head[1] & 0x7f {
        126 => {
            let mut b = [0u8; 2];
            fill(r, &mut b, end)?;
            let n = u64::from(u16::from_be_bytes(b));
            if n < 126 {
                return Err(WsError::Protocol("length not minimal"));
            }
            n
        }
        127 => {
            let mut b = [0u8; 8];
            fill(r, &mut b, end)?;
            let n = u64::from_be_bytes(b);
            if n >> 63 != 0 {
                return Err(WsError::Protocol("length top bit"));
            }
            if n < 65536 {
                return Err(WsError::Protocol("length not minimal"));
            }
            n
        }
        n => u64::from(n),
    };
    if opcode >= 8 && (!fin || len > 125) {
        return Err(WsError::Protocol("control frame"));
    }
    if len > max_payload as u64 {
        return Err(WsError::TooLarge);
    }
    let mut key = [0u8; 4];
    if masked {
        fill(r, &mut key, end)?;
    }
    let mut payload = vec![0u8; len as usize];
    fill(r, &mut payload, end)?;
    if masked {
        for (i, b) in payload.iter_mut().enumerate() {
            *b ^= key[i % 4];
        }
    }
    Ok(Frame {
        fin,
        opcode,
        payload,
    })
}

/// Write one complete frame (FIN set). `mask` is the key of a client frame.
pub fn write_frame<W: Write>(
    w: &mut W,
    opcode: u8,
    payload: &[u8],
    mask: Option<[u8; 4]>,
) -> io::Result<()> {
    let mut out = Vec::with_capacity(payload.len() + 14);
    out.push(0x80 | opcode);
    let flag = if mask.is_some() { 0x80 } else { 0 };
    match payload.len() {
        n if n < 126 => out.push(flag | n as u8),
        n if n < 65536 => {
            out.push(flag | 126);
            out.extend((n as u16).to_be_bytes());
        }
        n => {
            out.push(flag | 127);
            out.extend((n as u64).to_be_bytes());
        }
    }
    match mask {
        Some(key) => {
            out.extend(key);
            out.extend(payload.iter().enumerate().map(|(i, b)| b ^ key[i % 4]));
        }
        None => out.extend(payload),
    }
    w.write_all(&out)
}

#[derive(Debug, PartialEq, Eq)]
pub enum Incoming {
    Text(String),
    Binary(Vec<u8>),
    Ping(Vec<u8>),
    Pong(Vec<u8>),
    /// A close frame with its status code, when it has one.
    Close(Option<u16>),
}

/// Joins fragments to messages. Control frames may arrive between fragments.
#[derive(Debug)]
pub struct Reader {
    role: Role,
    max_message: usize,
    frame_limit: Option<Duration>,
    partial: Option<(u8, Vec<u8>)>,
}

impl Reader {
    pub fn new(role: Role, max_message: usize) -> Self {
        Self {
            role,
            max_message,
            frame_limit: None,
            partial: None,
        }
    }

    /// For a stream with a read timeout: the time in which a frame must arrive after its first
    /// byte. Without it a pause of one read timeout inside a frame is an error.
    pub fn with_frame_limit(mut self, limit: Duration) -> Self {
        self.frame_limit = Some(limit);
        self
    }

    pub fn next<R: Read>(&mut self, r: &mut R) -> Result<Incoming, WsError> {
        loop {
            let frame = read_frame_within(r, self.role, self.max_message, self.frame_limit)?;
            match frame.opcode {
                OP_PING => return Ok(Incoming::Ping(frame.payload)),
                OP_PONG => return Ok(Incoming::Pong(frame.payload)),
                OP_CLOSE => {
                    let code = match frame.payload.len() {
                        0 => None,
                        1 => return Err(WsError::Protocol("close payload")),
                        _ => Some(u16::from_be_bytes([frame.payload[0], frame.payload[1]])),
                    };
                    return Ok(Incoming::Close(code));
                }
                OP_CONTINUATION => {
                    let (opcode, mut data) = self
                        .partial
                        .take()
                        .ok_or(WsError::Protocol("continuation without start"))?;
                    if data.len() + frame.payload.len() > self.max_message {
                        return Err(WsError::TooLarge);
                    }
                    data.extend(frame.payload);
                    if frame.fin {
                        return Self::finish(opcode, data);
                    }
                    self.partial = Some((opcode, data));
                }
                opcode => {
                    if self.partial.is_some() {
                        return Err(WsError::Protocol("data frame inside a message"));
                    }
                    if frame.fin {
                        return Self::finish(opcode, frame.payload);
                    }
                    self.partial = Some((opcode, frame.payload));
                }
            }
        }
    }

    fn finish(opcode: u8, data: Vec<u8>) -> Result<Incoming, WsError> {
        if opcode == OP_TEXT {
            Ok(Incoming::Text(
                String::from_utf8(data).map_err(|_| WsError::Utf8)?,
            ))
        } else {
            Ok(Incoming::Binary(data))
        }
    }
}

/// The status of a close frame: the code and a short reason.
pub fn close_payload(code: u16, reason: &str) -> Vec<u8> {
    let mut out = code.to_be_bytes().to_vec();
    out.extend(&reason.as_bytes()[..reason.len().min(100)]);
    out
}

fn read_head<R: Read>(r: &mut R) -> Result<String, WsError> {
    let mut text = Vec::new();
    let mut byte = [0u8; 1];
    // One byte at a time: nothing after the header may be consumed.
    while !text.ends_with(b"\r\n\r\n") {
        if text.len() >= MAX_HEADER {
            return Err(WsError::Handshake("header too large"));
        }
        r.read_exact(&mut byte).map_err(|e| {
            if is_timeout(&e) {
                WsError::Handshake("timeout")
            } else {
                WsError::from(e)
            }
        })?;
        text.push(byte[0]);
    }
    String::from_utf8(text).map_err(|_| WsError::Handshake("header is not text"))
}

type Fields = Vec<(String, String)>;

fn headers(head: &str) -> Result<(Vec<&str>, Fields), WsError> {
    let mut lines = head.split("\r\n");
    let first: Vec<&str> = lines.next().unwrap_or("").split(' ').collect();
    let mut fields = Vec::new();
    for line in lines.filter(|l| !l.is_empty()) {
        let (name, value) = line
            .split_once(':')
            .ok_or(WsError::Handshake("header line"))?;
        if fields.len() >= 64 {
            return Err(WsError::Handshake("too many headers"));
        }
        fields.push((name.trim().to_ascii_lowercase(), value.trim().to_owned()));
    }
    Ok((first, fields))
}

fn field<'a>(fields: &'a [(String, String)], name: &str) -> Option<&'a str> {
    fields
        .iter()
        .find(|(n, _)| n == name)
        .map(|(_, v)| v.as_str())
}

fn has_token(value: Option<&str>, token: &str) -> bool {
    value.is_some_and(|v| v.split(',').any(|t| t.trim().eq_ignore_ascii_case(token)))
}

/// The request of a client that wants a WebSocket.
#[derive(Debug, PartialEq, Eq)]
pub struct Request {
    pub path: String,
    pub origin: Option<String>,
}

/// Read and check the opening request. `allowed_origins` limits browsers: a
/// request that carries an `Origin` header must list it (or `*`). A client
/// that is not a browser sends no origin.
pub fn accept<S: Read + Write>(
    stream: &mut S,
    allowed_origins: &[String],
) -> Result<Request, WsError> {
    let head = read_head(stream)?;
    let (first, fields) = headers(&head)?;
    let reject = |stream: &mut S, status: &str, why: &'static str| {
        let _ = write!(
            stream,
            "HTTP/1.1 {status}\r\nConnection: close\r\nContent-Length: 0\r\n\r\n"
        );
        Err(WsError::Handshake(why))
    };
    if first.len() != 3 || first[0] != "GET" || first[2] != "HTTP/1.1" {
        return reject(stream, "400 Bad Request", "request line");
    }
    if !field(&fields, "upgrade").is_some_and(|u| u.eq_ignore_ascii_case("websocket"))
        || !has_token(field(&fields, "connection"), "upgrade")
    {
        return reject(stream, "400 Bad Request", "not an upgrade");
    }
    if field(&fields, "sec-websocket-version") != Some("13") {
        return reject(stream, "426 Upgrade Required", "version");
    }
    let key = field(&fields, "sec-websocket-key").unwrap_or("");
    if base64_decode(key).is_none_or(|k| k.len() != 16) {
        return reject(stream, "400 Bad Request", "key");
    }
    let origin = field(&fields, "origin").map(str::to_owned);
    if let Some(o) = &origin {
        if !allowed_origins.iter().any(|a| a == "*" || a == o) {
            return reject(stream, "403 Forbidden", "origin");
        }
    }
    write!(
        stream,
        "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
        accept_key(key)
    )?;
    stream.flush()?;
    Ok(Request {
        path: first[1].to_owned(),
        origin,
    })
}

/// Send the opening request and check the answer.
pub fn connect<S: Read + Write>(stream: &mut S, host: &str, path: &str) -> Result<(), WsError> {
    let key = base64_encode(&random_bytes::<16>());
    write!(
        stream,
        "GET {path} HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
    )?;
    stream.flush()?;
    let head = read_head(stream)?;
    let (first, fields) = headers(&head)?;
    if first.len() < 2 || first[1] != "101" {
        return Err(WsError::Handshake("status"));
    }
    if !field(&fields, "upgrade").is_some_and(|u| u.eq_ignore_ascii_case("websocket"))
        || !has_token(field(&fields, "connection"), "upgrade")
        || field(&fields, "sec-websocket-accept") != Some(accept_key(&key).as_str())
    {
        return Err(WsError::Handshake("answer"));
    }
    Ok(())
}
