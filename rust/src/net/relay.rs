//! The relay: a small WebSocket server that connects the nodes of one group.
//! It numbers nothing and keeps nothing. A client says which room and which
//! rank it takes, and the relay tells the room who is there, forwards frames
//! between ranks and carries the offers, answers and candidates of WebRTC
//! (`SIGNAL`). A link that goes through the relay ([WebSocketLink]) is the
//! fallback of the WebRTC link.
//!
//! The messages are binary WebSocket messages, one record each, with
//! little-endian integers:
//!
//! | client to relay                     | relay to client                         |
//! | ----------------------------------- | --------------------------------------- |
//! | `HELLO 0x80 rank:u32 room:utf8`     | `PEERS 0x81 count:u32 ranks:u32...`     |
//! |                                     | `UP 0x82 rank:u32`, `DOWN 0x83 rank:u32` |
//! |                                     | `ERROR 0x84 text:utf8`                  |
//! | `DATA 0x90 to:u32 channel:u8 bytes` | `DATA 0x90 from:u32 channel:u8 bytes`   |
//! | `SIGNAL 0x91 to:u32 bytes`          | `SIGNAL 0x91 from:u32 bytes`            |
//!
//! `to` is `0xFFFFFFFF` for every other member of the room. `channel` is 0 for
//! reliable and 1 for best effort.
//!
//! Limits: a message larger than `max_message` ends the connection, the
//! outgoing queue of a client holds `queue_frames` messages and
//! `queue_bytes` bytes, a client that does not read reliable data is
//! disconnected, best-effort data is dropped for it, a client that is silent
//! for `idle_timeout` or that needs longer than that for one frame is
//! disconnected, a malformed message ends the connection. At most one ping and
//! one answer to a ping wait for a client.
//! The default address is the loopback address. A browser must be listed in
//! `allowed_origins`.

use super::frame::{Channel, NetError, PeerId};
use super::link::{Link, LinkEvent};
use super::websocket::{self as ws, close_payload, Incoming, Reader, Role, WsError};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, RecvTimeoutError, SyncSender};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const HELLO: u8 = 0x80;
pub const PEERS: u8 = 0x81;
pub const UP: u8 = 0x82;
pub const DOWN: u8 = 0x83;
pub const ERROR: u8 = 0x84;
pub const DATA: u8 = 0x90;
pub const SIGNAL: u8 = 0x91;
pub const ALL: u32 = u32::MAX;

#[derive(Clone, Debug)]
pub struct RelayConfig {
    pub bind: SocketAddr,
    pub max_message: usize,
    pub max_clients: usize,
    pub max_rooms: usize,
    pub queue_frames: usize,
    pub queue_bytes: usize,
    pub handshake_timeout: Duration,
    pub hello_timeout: Duration,
    pub ping_interval: Duration,
    pub idle_timeout: Duration,
    pub allowed_origins: Vec<String>,
}

impl Default for RelayConfig {
    fn default() -> Self {
        Self {
            bind: SocketAddr::from(([127, 0, 0, 1], 0)),
            max_message: 64 * 1024,
            max_clients: 64,
            max_rooms: 16,
            queue_frames: 256,
            queue_bytes: 1 << 20,
            handshake_timeout: Duration::from_secs(5),
            hello_timeout: Duration::from_secs(5),
            ping_interval: Duration::from_secs(10),
            idle_timeout: Duration::from_secs(30),
            allowed_origins: Vec::new(),
        }
    }
}

#[derive(Debug, Default)]
struct Stats {
    accepted: AtomicU64,
    rejected: AtomicU64,
    forwarded: AtomicU64,
    dropped: AtomicU64,
    slow: AtomicU64,
    malformed: AtomicU64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RelayStats {
    pub accepted: u64,
    pub rejected: u64,
    pub forwarded: u64,
    pub dropped: u64,
    pub slow_clients: u64,
    pub malformed: u64,
}

enum Out {
    Binary(Vec<u8>),
    Ping,
    Pong(Vec<u8>),
    Close(u16, &'static str),
}

#[derive(Default)]
struct OutState {
    queue: VecDeque<Out>,
    bytes: usize,
    closed: bool,
}

struct Outbox {
    state: Mutex<OutState>,
    wake: Condvar,
    // A second handle of the socket. Shutting it wakes the reader and the writer of the client.
    socket: Option<TcpStream>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Outbox {
    fn new(socket: Option<TcpStream>) -> Self {
        Self {
            state: Mutex::default(),
            wake: Condvar::new(),
            socket,
        }
    }

    fn kill(&self) {
        if let Some(socket) = &self.socket {
            let _ = socket.shutdown(std::net::Shutdown::Both);
        }
    }

    // `false` when the client is slow and the connection ends.
    fn push_data(&self, bytes: Vec<u8>, reliable: bool, shared: &Shared) -> bool {
        let mut state = lock(&self.state);
        if state.closed {
            return false;
        }
        if state.queue.len() >= shared.config.queue_frames
            || state.bytes + bytes.len() > shared.config.queue_bytes
        {
            if !reliable {
                shared.stats.dropped.fetch_add(1, Ordering::Relaxed);
                return true;
            }
            shared.stats.slow.fetch_add(1, Ordering::Relaxed);
            state.queue.clear();
            state.bytes = 0;
            state.queue.push_back(Out::Close(1008, "queue full"));
            state.closed = true;
            self.wake.notify_all();
            self.kill();
            return false;
        }
        state.bytes += bytes.len();
        state.queue.push_back(Out::Binary(bytes));
        self.wake.notify_all();
        true
    }

    fn push_control(&self, item: Out) {
        let mut state = lock(&self.state);
        if state.closed {
            return;
        }
        // An unsent ping or answer is replaced, so a client that does not read cannot fill the
        // queue. RFC 6455, 5.5.3 asks only for the answer to the last ping.
        match item {
            Out::Close(..) => state.closed = true,
            Out::Ping => state.queue.retain(|queued| !matches!(queued, Out::Ping)),
            Out::Pong(_) => state.queue.retain(|queued| !matches!(queued, Out::Pong(_))),
            Out::Binary(_) => {}
        }
        state.queue.push_back(item);
        self.wake.notify_all();
    }

    // Let the writer send what is queued and then close the socket.
    fn finish(&self) {
        let mut state = lock(&self.state);
        state.closed = true;
        self.wake.notify_all();
    }

    // The connection failed: stop at once and wake the reader.
    fn shut(&self) {
        let mut state = lock(&self.state);
        state.closed = true;
        self.wake.notify_all();
        self.kill();
    }
}

struct Shared {
    config: RelayConfig,
    rooms: Mutex<HashMap<String, BTreeMap<PeerId, Arc<Outbox>>>>,
    clients: AtomicUsize,
    stop: AtomicBool,
    stats: Stats,
}

pub struct Relay {
    shared: Arc<Shared>,
    addr: SocketAddr,
    accept: Option<JoinHandle<()>>,
}

impl Relay {
    pub fn start(config: RelayConfig) -> std::io::Result<Relay> {
        let listener = TcpListener::bind(config.bind)?;
        listener.set_nonblocking(true)?;
        let addr = listener.local_addr()?;
        let shared = Arc::new(Shared {
            config,
            rooms: Mutex::new(HashMap::new()),
            clients: AtomicUsize::new(0),
            stop: AtomicBool::new(false),
            stats: Stats::default(),
        });
        let inner = shared.clone();
        let accept = thread::spawn(move || {
            while !inner.stop.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        if inner.clients.load(Ordering::Relaxed) >= inner.config.max_clients {
                            inner.stats.rejected.fetch_add(1, Ordering::Relaxed);
                            continue;
                        }
                        inner.clients.fetch_add(1, Ordering::Relaxed);
                        let shared = inner.clone();
                        thread::spawn(move || {
                            let _ = stream.set_nonblocking(false);
                            serve(&shared, stream);
                            shared.clients.fetch_sub(1, Ordering::Relaxed);
                        });
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(5))
                    }
                    Err(_) => thread::sleep(Duration::from_millis(50)),
                }
            }
        });
        Ok(Relay {
            shared,
            addr,
            accept: Some(accept),
        })
    }

    pub fn addr(&self) -> SocketAddr {
        self.addr
    }

    pub fn stats(&self) -> RelayStats {
        let s = &self.shared.stats;
        RelayStats {
            accepted: s.accepted.load(Ordering::Relaxed),
            rejected: s.rejected.load(Ordering::Relaxed),
            forwarded: s.forwarded.load(Ordering::Relaxed),
            dropped: s.dropped.load(Ordering::Relaxed),
            slow_clients: s.slow.load(Ordering::Relaxed),
            malformed: s.malformed.load(Ordering::Relaxed),
        }
    }

    /// Clients connected now.
    pub fn clients(&self) -> usize {
        self.shared.clients.load(Ordering::Relaxed)
    }

    /// Stop accepting and ask every client to close.
    pub fn stop(mut self) {
        self.shutdown();
    }

    fn shutdown(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.accept.take() {
            let _ = handle.join();
        }
        for room in lock(&self.shared.rooms).values() {
            for outbox in room.values() {
                outbox.push_control(Out::Close(1001, "going away"));
            }
        }
    }
}

impl Drop for Relay {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn valid_room(room: &str) -> bool {
    (1..=64).contains(&room.len())
        && room
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b'-'))
}

fn write_loop(mut stream: TcpStream, outbox: Arc<Outbox>) {
    loop {
        let item = {
            let mut state = lock(&outbox.state);
            loop {
                if let Some(item) = state.queue.pop_front() {
                    if let Out::Binary(b) = &item {
                        state.bytes -= b.len();
                    }
                    break item;
                }
                if state.closed {
                    let _ = stream.shutdown(std::net::Shutdown::Both);
                    return;
                }
                state = outbox.wake.wait(state).unwrap_or_else(|e| e.into_inner());
            }
        };
        let (opcode, payload) = match item {
            Out::Binary(b) => (ws::OP_BINARY, b),
            Out::Ping => (ws::OP_PING, Vec::new()),
            Out::Pong(p) => (ws::OP_PONG, p),
            Out::Close(code, why) => (ws::OP_CLOSE, close_payload(code, why)),
        };
        let last = opcode == ws::OP_CLOSE;
        if ws::write_frame(&mut stream, opcode, &payload, None).is_err() || last {
            let _ = stream.flush();
            let _ = stream.shutdown(std::net::Shutdown::Both);
            outbox.shut();
            return;
        }
    }
}

// The stream of a client during its handshake, which ends at `end` however the bytes arrive.
struct Opening<'a> {
    stream: &'a mut TcpStream,
    end: Instant,
}

impl Read for Opening<'_> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if Instant::now() >= self.end {
            return Err(ErrorKind::TimedOut.into());
        }
        self.stream.read(buf)
    }
}

impl Write for Opening<'_> {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.stream.write(buf)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.stream.flush()
    }
}

enum Fault {
    Protocol(&'static str),
}

fn serve(shared: &Arc<Shared>, mut stream: TcpStream) {
    let config = &shared.config;
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(config.handshake_timeout));
    let _ = stream.set_write_timeout(Some(config.idle_timeout));
    let mut opening = Opening {
        stream: &mut stream,
        end: Instant::now() + config.handshake_timeout,
    };
    if ws::accept(&mut opening, &config.allowed_origins).is_err() {
        shared.stats.rejected.fetch_add(1, Ordering::Relaxed);
        return;
    }
    shared.stats.accepted.fetch_add(1, Ordering::Relaxed);
    // A short read timeout lets the loop see that the outbox was closed (a slow client).
    let tick = config.ping_interval.min(Duration::from_millis(50));
    let _ = stream.set_read_timeout(Some(tick));
    let (Ok(writer_stream), Ok(kill_stream)) = (stream.try_clone(), stream.try_clone()) else {
        return;
    };
    let outbox = Arc::new(Outbox::new(Some(kill_stream)));
    let writer = {
        let outbox = outbox.clone();
        thread::spawn(move || write_loop(writer_stream, outbox))
    };
    let mut reader =
        Reader::new(Role::Server, config.max_message).with_frame_limit(config.idle_timeout);
    let mut member: Option<(String, PeerId)> = None;
    let (born, mut last_rx, mut last_ping) = (Instant::now(), Instant::now(), Instant::now());
    loop {
        let item = reader.next(&mut stream);
        match item {
            Ok(Incoming::Binary(message)) => {
                last_rx = Instant::now();
                if let Err(Fault::Protocol(why)) = handle(shared, &outbox, &mut member, &message) {
                    shared.stats.malformed.fetch_add(1, Ordering::Relaxed);
                    let mut error = vec![ERROR];
                    error.extend(why.as_bytes());
                    let _ = outbox.push_data(error, true, shared);
                    outbox.push_control(Out::Close(1002, why));
                    break;
                }
            }
            Ok(Incoming::Ping(p)) => {
                last_rx = Instant::now();
                outbox.push_control(Out::Pong(p));
            }
            Ok(Incoming::Pong(_)) => last_rx = Instant::now(),
            Ok(Incoming::Text(_)) => {
                shared.stats.malformed.fetch_add(1, Ordering::Relaxed);
                outbox.push_control(Out::Close(1003, "binary only"));
                break;
            }
            Ok(Incoming::Close(_)) => {
                outbox.push_control(Out::Close(1000, ""));
                break;
            }
            Err(WsError::Idle) => {
                if lock(&outbox.state).closed {
                    break;
                }
                let silent = last_rx.elapsed();
                if (member.is_none() && born.elapsed() > config.hello_timeout)
                    || silent > config.idle_timeout
                {
                    outbox.push_control(Out::Close(1008, "timeout"));
                    break;
                }
                if last_ping.elapsed() >= config.ping_interval {
                    last_ping = Instant::now();
                    outbox.push_control(Out::Ping);
                }
            }
            Err(WsError::TooLarge) => {
                shared.stats.malformed.fetch_add(1, Ordering::Relaxed);
                outbox.push_control(Out::Close(1009, "message too large"));
                break;
            }
            Err(WsError::Protocol(why)) => {
                shared.stats.malformed.fetch_add(1, Ordering::Relaxed);
                outbox.push_control(Out::Close(1002, why));
                break;
            }
            Err(WsError::Utf8) => {
                outbox.push_control(Out::Close(1007, "text"));
                break;
            }
            Err(_) => break,
        }
        if lock(&outbox.state).closed {
            break;
        }
    }
    if let Some((room, rank)) = member {
        let mut rooms = lock(&shared.rooms);
        if let Some(members) = rooms.get_mut(&room) {
            if members.get(&rank).is_some_and(|o| Arc::ptr_eq(o, &outbox)) {
                members.remove(&rank);
                let mut down = vec![DOWN];
                down.extend(rank.to_le_bytes());
                for other in members.values() {
                    other.push_data(down.clone(), true, shared);
                }
            }
            if members.is_empty() {
                rooms.remove(&room);
            }
        }
    }
    outbox.finish();
    let _ = writer.join();
}

fn handle(
    shared: &Arc<Shared>,
    outbox: &Arc<Outbox>,
    member: &mut Option<(String, PeerId)>,
    message: &[u8],
) -> Result<(), Fault> {
    let bad = Fault::Protocol;
    let kind = *message.first().ok_or(bad("empty message"))?;
    let word = |at: usize| -> Option<u32> {
        Some(u32::from_le_bytes(
            message.get(at..at + 4)?.try_into().ok()?,
        ))
    };
    match (kind, member.as_ref()) {
        (HELLO, None) => {
            let rank = word(1).ok_or(bad("short hello"))?;
            let room = std::str::from_utf8(&message[5..]).map_err(|_| bad("room name"))?;
            if rank == ALL || !valid_room(room) {
                return Err(bad("rank or room"));
            }
            let mut rooms = lock(&shared.rooms);
            if !rooms.contains_key(room) && rooms.len() >= shared.config.max_rooms {
                return Err(bad("too many rooms"));
            }
            let members = rooms.entry(room.to_owned()).or_default();
            if members.contains_key(&rank) {
                return Err(bad("rank in use"));
            }
            let mut peers = vec![PEERS];
            peers.extend((members.len() as u32).to_le_bytes());
            for other in members.keys() {
                peers.extend(other.to_le_bytes());
            }
            outbox.push_data(peers, true, shared);
            let mut up = vec![UP];
            up.extend(rank.to_le_bytes());
            for other in members.values() {
                other.push_data(up.clone(), true, shared);
            }
            members.insert(rank, outbox.clone());
            *member = Some((room.to_owned(), rank));
            Ok(())
        }
        (DATA | SIGNAL, Some((room, from))) => {
            let to = word(1).ok_or(bad("short message"))?;
            let (channel, body) = if kind == DATA {
                (*message.get(5).ok_or(bad("short data"))?, 6)
            } else {
                (0, 5)
            };
            if channel > 1 || (kind == SIGNAL && to == ALL) {
                return Err(bad("channel or destination"));
            }
            let mut out = vec![kind];
            out.extend(from.to_le_bytes());
            if kind == DATA {
                out.push(channel);
            }
            out.extend(&message[body..]);
            let targets: Vec<Arc<Outbox>> = {
                let rooms = lock(&shared.rooms);
                let Some(members) = rooms.get(room) else {
                    return Ok(());
                };
                if to == ALL {
                    members
                        .iter()
                        .filter(|(r, _)| **r != *from)
                        .map(|(_, o)| o.clone())
                        .collect()
                } else {
                    members.get(&to).cloned().into_iter().collect()
                }
            };
            for target in targets {
                if target.push_data(out.clone(), channel == 0, shared) {
                    shared.stats.forwarded.fetch_add(1, Ordering::Relaxed);
                }
            }
            Ok(())
        }
        (HELLO, Some(_)) => Err(bad("second hello")),
        (DATA | SIGNAL, None) => Err(bad("hello first")),
        _ => Err(bad("unknown message")),
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RelayEvent {
    PeerUp(PeerId),
    PeerDown(PeerId),
    Data {
        from: PeerId,
        channel: Channel,
        bytes: Vec<u8>,
    },
    Signal {
        from: PeerId,
        bytes: Vec<u8>,
    },
    /// The relay refused something and says why.
    Error(String),
    Closed,
}

/// A client of the relay.
pub struct RelayClient {
    rank: PeerId,
    writer: Arc<Mutex<TcpStream>>,
    events: Receiver<RelayEvent>,
    reader: Option<JoinHandle<()>>,
}

impl RelayClient {
    /// Connect, shake hands and take `rank` in `room`.
    pub fn connect(
        addr: impl ToSocketAddrs,
        room: &str,
        rank: PeerId,
        max_message: usize,
        timeout: Duration,
    ) -> Result<Self, WsError> {
        let addr = addr
            .to_socket_addrs()
            .map_err(WsError::from)?
            .next()
            .ok_or(WsError::Handshake("address"))?;
        let mut stream = TcpStream::connect_timeout(&addr, timeout)?;
        stream.set_nodelay(true)?;
        stream.set_read_timeout(Some(timeout))?;
        stream.set_write_timeout(Some(timeout))?;
        ws::connect(&mut stream, &addr.to_string(), "/")?;
        let mut hello = vec![HELLO];
        hello.extend(rank.to_le_bytes());
        hello.extend(room.as_bytes());
        ws::write_frame(
            &mut stream,
            ws::OP_BINARY,
            &hello,
            Some(ws::random_bytes::<4>()),
        )?;
        // The read side may wait without limit: the relay pings.
        stream.set_read_timeout(None)?;
        let writer = Arc::new(Mutex::new(stream.try_clone()?));
        let (tx, events) = sync_channel(1024);
        let pong = writer.clone();
        let reader = thread::spawn(move || read_loop(stream, tx, pong, max_message));
        Ok(Self {
            rank,
            writer,
            events,
            reader: Some(reader),
        })
    }

    pub fn rank(&self) -> PeerId {
        self.rank
    }

    fn write(&self, opcode: u8, payload: &[u8]) -> Result<(), WsError> {
        let mut stream = lock(&self.writer);
        ws::write_frame(&mut *stream, opcode, payload, Some(ws::random_bytes::<4>()))?;
        Ok(())
    }

    pub fn send_data(&self, to: u32, channel: Channel, bytes: &[u8]) -> Result<(), WsError> {
        let mut message = vec![DATA];
        message.extend(to.to_le_bytes());
        message.push(u8::from(channel == Channel::BestEffort));
        message.extend(bytes);
        self.write(ws::OP_BINARY, &message)
    }

    pub fn send_signal(&self, to: PeerId, bytes: &[u8]) -> Result<(), WsError> {
        let mut message = vec![SIGNAL];
        message.extend(to.to_le_bytes());
        message.extend(bytes);
        self.write(ws::OP_BINARY, &message)
    }

    pub fn poll(&self, timeout: Duration) -> Option<RelayEvent> {
        match self.events.recv_timeout(timeout) {
            Ok(event) => Some(event),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => Some(RelayEvent::Closed),
        }
    }

    /// Close with the close handshake.
    pub fn close(&self) {
        let _ = self.write(ws::OP_CLOSE, &close_payload(1000, ""));
    }
}

impl Drop for RelayClient {
    fn drop(&mut self) {
        self.close();
        let _ = lock(&self.writer).shutdown(std::net::Shutdown::Both);
        // The reader can wait for room in a full channel. Without a receiver its send fails.
        drop(std::mem::replace(&mut self.events, sync_channel(0).1));
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}

fn read_loop(
    mut stream: TcpStream,
    tx: SyncSender<RelayEvent>,
    writer: Arc<Mutex<TcpStream>>,
    max_message: usize,
) {
    let mut reader = Reader::new(Role::Client, max_message);
    loop {
        let events = match reader.next(&mut stream) {
            Ok(Incoming::Binary(m)) => match decode(&m) {
                Some(events) => events,
                None => break,
            },
            Ok(Incoming::Ping(p)) => {
                let mut w = lock(&writer);
                let _ = ws::write_frame(&mut *w, ws::OP_PONG, &p, Some(ws::random_bytes::<4>()));
                continue;
            }
            Ok(Incoming::Pong(_) | Incoming::Text(_)) => continue,
            Ok(Incoming::Close(_)) | Err(_) => break,
        };
        for event in events {
            if tx.send(event).is_err() {
                return;
            }
        }
    }
    let _ = tx.send(RelayEvent::Closed);
}

// One message of the relay as events. `None` for a message that does not parse.
fn decode(m: &[u8]) -> Option<Vec<RelayEvent>> {
    let word = |at: usize| -> Option<u32> {
        Some(u32::from_le_bytes(m.get(at..at + 4)?.try_into().ok()?))
    };
    let one = |event| Some(vec![event]);
    match *m.first()? {
        PEERS => {
            let count = word(1)? as usize;
            (m.len() == 5 + 4 * count).then_some(())?;
            (0..count)
                .map(|i| Some(RelayEvent::PeerUp(word(5 + 4 * i)?)))
                .collect()
        }
        UP => one(RelayEvent::PeerUp(word(1)?)),
        DOWN => one(RelayEvent::PeerDown(word(1)?)),
        ERROR => one(RelayEvent::Error(
            String::from_utf8_lossy(&m[1..]).into_owned(),
        )),
        DATA => one(RelayEvent::Data {
            from: word(1)?,
            channel: if *m.get(5)? == 0 {
                Channel::Reliable
            } else {
                Channel::BestEffort
            },
            bytes: m[6..].to_vec(),
        }),
        SIGNAL => one(RelayEvent::Signal {
            from: word(1)?,
            bytes: m[5..].to_vec(),
        }),
        _ => None,
    }
}

/// A [Link] through the relay.
pub struct WebSocketLink {
    client: RelayClient,
}

impl WebSocketLink {
    pub fn connect(
        addr: impl ToSocketAddrs,
        room: &str,
        rank: PeerId,
        max_message: usize,
        timeout: Duration,
    ) -> Result<Self, WsError> {
        Ok(Self {
            client: RelayClient::connect(addr, room, rank, max_message, timeout)?,
        })
    }
}

impl Link for WebSocketLink {
    fn local(&self) -> PeerId {
        self.client.rank()
    }

    fn send(&mut self, to: PeerId, channel: Channel, bytes: &[u8]) -> Result<(), NetError> {
        self.client
            .send_data(to, channel, bytes)
            .map_err(|_| NetError::Closed)
    }

    fn poll(&mut self, timeout: Duration) -> Result<Option<LinkEvent>, NetError> {
        loop {
            return match self.client.poll(timeout) {
                None => Ok(None),
                Some(RelayEvent::PeerUp(p)) => Ok(Some(LinkEvent::PeerUp(p))),
                Some(RelayEvent::PeerDown(p)) => Ok(Some(LinkEvent::PeerDown(p))),
                Some(RelayEvent::Data { from, bytes, .. }) => {
                    Ok(Some(LinkEvent::Frame { from, bytes }))
                }
                Some(RelayEvent::Signal { .. }) => continue,
                Some(RelayEvent::Error(_) | RelayEvent::Closed) => Err(NetError::Closed),
            };
        }
    }

    fn close(&mut self, _peer: PeerId) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    // A client that sends pings and does not read must not grow the queue of its answers.
    #[test]
    fn unsent_answers_to_pings_do_not_pile_up() {
        let outbox = Outbox::new(None);
        for i in 0..10_000u32 {
            outbox.push_control(Out::Pong(i.to_le_bytes().to_vec()));
            outbox.push_control(Out::Ping);
        }
        let state = lock(&outbox.state);
        assert!(state.queue.len() <= 2, "{} queued", state.queue.len());
        // The answer that remains is the one to the last ping.
        assert!(state
            .queue
            .iter()
            .any(|item| matches!(item, Out::Pong(p) if *p == 9_999u32.to_le_bytes())));
    }
}
