//! A minimal STUN client (RFC 5389). When the settings name STUN servers, the
//! link asks each one once, from the socket of the link, which address and
//! port the socket has outside of a NAT. The answer becomes a server-reflexive
//! candidate. With no server named, nothing here runs.

use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};
use str0m::Candidate;

const COOKIE: [u8; 4] = [0x21, 0x12, 0xA4, 0x42];
const BINDING_REQUEST: [u8; 2] = [0x00, 0x01];
const BINDING_SUCCESS: [u8; 2] = [0x01, 0x01];
const MAPPED_ADDRESS: u16 = 0x0001;
const XOR_MAPPED_ADDRESS: u16 = 0x0020;

/// A Binding request with no attribute.
pub(crate) fn request(transaction: &[u8; 12]) -> [u8; 20] {
    let mut message = [0u8; 20];
    message[0..2].copy_from_slice(&BINDING_REQUEST);
    message[4..8].copy_from_slice(&COOKIE);
    message[8..20].copy_from_slice(transaction);
    message
}

fn xor_address(value: &[u8], transaction: &[u8; 12]) -> Option<SocketAddr> {
    let port = u16::from_be_bytes([*value.get(2)?, *value.get(3)?]) ^ 0x2112;
    match *value.get(1)? {
        1 => {
            let mut octets: [u8; 4] = value.get(4..8)?.try_into().ok()?;
            octets.iter_mut().zip(COOKIE).for_each(|(o, c)| *o ^= c);
            Some(SocketAddr::new(IpAddr::V4(Ipv4Addr::from(octets)), port))
        }
        2 => {
            let mut octets: [u8; 16] = value.get(4..20)?.try_into().ok()?;
            let key: Vec<u8> = COOKIE.iter().chain(transaction).copied().collect();
            octets.iter_mut().zip(key).for_each(|(o, k)| *o ^= k);
            Some(SocketAddr::new(IpAddr::V6(Ipv6Addr::from(octets)), port))
        }
        _ => None,
    }
}

fn plain_address(value: &[u8]) -> Option<SocketAddr> {
    let port = u16::from_be_bytes([*value.get(2)?, *value.get(3)?]);
    match *value.get(1)? {
        1 => {
            let octets: [u8; 4] = value.get(4..8)?.try_into().ok()?;
            Some(SocketAddr::new(IpAddr::V4(Ipv4Addr::from(octets)), port))
        }
        2 => {
            let octets: [u8; 16] = value.get(4..20)?.try_into().ok()?;
            Some(SocketAddr::new(IpAddr::V6(Ipv6Addr::from(octets)), port))
        }
        _ => None,
    }
}

/// The address in a Binding success response to the request with `transaction`.
pub(crate) fn mapped_address(response: &[u8], transaction: &[u8; 12]) -> Option<SocketAddr> {
    if response.len() < 20
        || response[0..2] != BINDING_SUCCESS
        || response[4..8] != COOKIE
        || response[8..20] != transaction[..]
    {
        return None;
    }
    let length = usize::from(u16::from_be_bytes([response[2], response[3]]));
    let body = response.get(20..20 + length)?;
    let (mut at, mut plain) = (0, None);
    while at + 4 <= body.len() {
        let kind = u16::from_be_bytes([body[at], body[at + 1]]);
        let size = usize::from(u16::from_be_bytes([body[at + 2], body[at + 3]]));
        let value = body.get(at + 4..at + 4 + size)?;
        match kind {
            XOR_MAPPED_ADDRESS => return xor_address(value, transaction),
            MAPPED_ADDRESS => plain = plain_address(value),
            _ => {}
        }
        at += 4 + size.div_ceil(4) * 4;
    }
    plain
}

fn transaction() -> [u8; 12] {
    let mut id = [0u8; 12];
    for chunk in id.chunks_mut(8) {
        let random = RandomState::new().build_hasher().finish().to_le_bytes();
        chunk.copy_from_slice(&random[..chunk.len()]);
    }
    id
}

/// Ask every server once and return a server-reflexive candidate for each
/// address that differs from the address of the socket. A server that does
/// not answer in `timeout` is skipped.
pub(crate) fn gather(
    socket: &UdpSocket,
    base: SocketAddr,
    servers: &[String],
    timeout: Duration,
) -> Vec<Candidate> {
    let mut found: Vec<Candidate> = Vec::new();
    let mut buffer = [0u8; 1500];
    for server in servers {
        let Some(address) = server.to_socket_addrs().ok().and_then(|mut a| a.next()) else {
            continue;
        };
        let id = transaction();
        if socket.send_to(&request(&id), address).is_err() {
            continue;
        }
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() || socket.set_read_timeout(Some(left)).is_err() {
                break;
            }
            let Ok((size, from)) = socket.recv_from(&mut buffer) else {
                break;
            };
            if from != address {
                continue;
            }
            if let Some(mapped) = mapped_address(&buffer[..size], &id) {
                if mapped != base && !found.iter().any(|c| c.addr() == mapped) {
                    if let Ok(candidate) = Candidate::server_reflexive(mapped, base, "udp") {
                        found.push(candidate);
                    }
                }
                break;
            }
        }
    }
    let _ = socket.set_read_timeout(None);
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A success response as a server writes it.
    fn response(transaction: &[u8; 12], attribute: u16, value: &[u8]) -> Vec<u8> {
        let mut message = Vec::new();
        message.extend(BINDING_SUCCESS);
        message.extend(((4 + value.len()) as u16).to_be_bytes());
        message.extend(COOKIE);
        message.extend(transaction);
        message.extend(attribute.to_be_bytes());
        message.extend((value.len() as u16).to_be_bytes());
        message.extend(value);
        message
    }

    #[test]
    fn a_request_has_the_header_of_rfc_5389() {
        let id = [7u8; 12];
        let message = request(&id);
        assert_eq!(&message[0..4], &[0, 1, 0, 0]);
        assert_eq!(&message[4..8], &COOKIE);
        assert_eq!(&message[8..], &id);
    }

    #[test]
    fn the_xor_mapped_address_of_the_rfc_example_is_read() {
        // RFC 5769 section 2.2: 192.0.2.1 port 32853.
        let id = [
            0xb7, 0xe7, 0xa7, 0x01, 0xbc, 0x34, 0xd6, 0x86, 0xfa, 0x87, 0xdf, 0xae,
        ];
        let value = [0x00, 0x01, 0xa1, 0x47, 0xe1, 0x12, 0xa6, 0x43];
        let message = response(&id, XOR_MAPPED_ADDRESS, &value);
        assert_eq!(
            mapped_address(&message, &id),
            Some("192.0.2.1:32853".parse().unwrap())
        );
    }

    /// Encode `address` as a XOR-MAPPED-ADDRESS value for an IPv4 address.
    fn xor_value(address: std::net::SocketAddrV4) -> Vec<u8> {
        let port = address.port() ^ 0x2112;
        let mut octets = address.ip().octets();
        octets.iter_mut().zip(COOKIE).for_each(|(o, c)| *o ^= c);
        let mut value = vec![0, 1];
        value.extend(port.to_be_bytes());
        value.extend(octets);
        value
    }

    #[test]
    fn a_server_that_answers_gives_a_server_reflexive_candidate() {
        let server = UdpSocket::bind("127.0.0.1:0").unwrap();
        let server_address = server.local_addr().unwrap();
        let mapped: std::net::SocketAddrV4 = "203.0.113.9:4000".parse().unwrap();
        let thread = std::thread::spawn(move || {
            let mut buffer = [0u8; 64];
            server
                .set_read_timeout(Some(Duration::from_secs(5)))
                .unwrap();
            let (size, client) = server.recv_from(&mut buffer).unwrap();
            assert_eq!(size, 20);
            let id: [u8; 12] = buffer[8..20].try_into().unwrap();
            let reply = response(&id, XOR_MAPPED_ADDRESS, &xor_value(mapped));
            server.send_to(&reply, client).unwrap();
        });
        let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
        let base = socket.local_addr().unwrap();
        // A name that does not resolve and a server that is silent give nothing.
        let silent = UdpSocket::bind("127.0.0.1:0").unwrap();
        let servers = vec![
            "no-such-host.invalid:3478".to_owned(),
            silent.local_addr().unwrap().to_string(),
            server_address.to_string(),
        ];
        let found = gather(&socket, base, &servers, Duration::from_millis(300));
        thread.join().unwrap();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].addr(), std::net::SocketAddr::V4(mapped));
        assert_eq!(found[0].kind(), str0m::CandidateKind::ServerReflexive);
        assert!(gather(&socket, base, &[], Duration::from_millis(10)).is_empty());
    }

    #[test]
    fn a_plain_mapped_address_is_read_and_a_wrong_transaction_is_refused() {
        let id = [1u8; 12];
        let value = [0x00, 0x01, 0x13, 0x88, 10, 0, 0, 5];
        let message = response(&id, MAPPED_ADDRESS, &value);
        assert_eq!(
            mapped_address(&message, &id),
            Some("10.0.0.5:5000".parse().unwrap())
        );
        assert_eq!(mapped_address(&message, &[2u8; 12]), None);
        assert_eq!(mapped_address(&message[..19], &id), None);
    }
}
