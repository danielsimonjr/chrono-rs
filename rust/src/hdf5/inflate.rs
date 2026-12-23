//! zlib (RFC 1950) around DEFLATE (RFC 1951): the decoder of the HDF5 deflate filter
//! (filter 1, `H5Z_FILTER_DEFLATE`). The tests hold a compressor with fixed Huffman
//! codes; the writer stores data uncompressed, as `ChOutputHDF5` does.
//!
//! The decoder reads untrusted bytes. It stops with [None] at the first malformed
//! code, at a mismatched Adler-32, or when the output would exceed `limit` bytes.

const MAX_BITS: usize = 15;

struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    bit: u32,
    held: u32,
}

impl Bits<'_> {
    fn need(&mut self, n: u32) -> Option<u32> {
        while self.held < n {
            let byte = *self.data.get(self.pos)?;
            self.pos += 1;
            self.bit |= u32::from(byte) << self.held;
            self.held += 8;
        }
        let value = self.bit & ((1u32 << n) - 1);
        self.bit >>= n;
        self.held -= n;
        Some(value)
    }

    fn align(&mut self) {
        self.bit = 0;
        self.held = 0;
    }
}

/// Canonical Huffman table: code counts per length and symbols in code order.
struct Huffman {
    count: [u16; MAX_BITS + 1],
    symbol: Vec<u16>,
}

impl Huffman {
    /// Build from code lengths. Over-subscribed sets are rejected; incomplete sets are
    /// allowed (RFC 1951 permits one distance code), and a code that is not assigned
    /// fails at decode time.
    fn new(lengths: &[u8]) -> Option<Self> {
        let mut count = [0u16; MAX_BITS + 1];
        for &l in lengths {
            *count.get_mut(usize::from(l))? += 1;
        }
        count[0] = 0;
        let mut left: i32 = 1;
        for &c in &count[1..] {
            left = left * 2 - i32::from(c);
            if left < 0 {
                return None;
            }
        }
        let mut offsets = [0u16; MAX_BITS + 2];
        for len in 1..=MAX_BITS {
            offsets[len + 1] = offsets[len] + count[len];
        }
        let mut symbol = vec![0u16; usize::from(offsets[MAX_BITS + 1])];
        for (s, &l) in lengths.iter().enumerate() {
            if l != 0 {
                let slot = &mut offsets[usize::from(l)];
                symbol[usize::from(*slot)] = s as u16;
                *slot += 1;
            }
        }
        Some(Self { count, symbol })
    }

    fn decode(&self, bits: &mut Bits) -> Option<u16> {
        let (mut code, mut first, mut index) = (0i32, 0i32, 0i32);
        for len in 1..=MAX_BITS {
            code |= bits.need(1)? as i32;
            let count = i32::from(self.count[len]);
            if code - count < first {
                return self.symbol.get((index + code - first) as usize).copied();
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        None
    }
}

const LENGTH_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LENGTH_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

fn fixed_lengths() -> ([u8; 288], [u8; 30]) {
    let mut lit = [8u8; 288];
    lit[144..256].fill(9);
    lit[256..280].fill(7);
    (lit, [5u8; 30])
}

fn codes(
    bits: &mut Bits,
    out: &mut Vec<u8>,
    lit: &Huffman,
    dist: &Huffman,
    limit: usize,
) -> Option<()> {
    loop {
        let symbol = lit.decode(bits)?;
        match symbol {
            0..=255 => {
                if out.len() >= limit {
                    return None;
                }
                out.push(symbol as u8);
            }
            256 => return Some(()),
            _ => {
                let i = usize::from(symbol - 257);
                let len = usize::from(*LENGTH_BASE.get(i)?)
                    + bits.need(u32::from(LENGTH_EXTRA[i]))? as usize;
                let d = usize::from(dist.decode(bits)?);
                let distance =
                    usize::from(*DIST_BASE.get(d)?) + bits.need(u32::from(DIST_EXTRA[d]))? as usize;
                if distance > out.len() || len > limit - out.len() {
                    return None;
                }
                let start = out.len() - distance;
                for k in 0..len {
                    out.push(out[start + k]);
                }
            }
        }
    }
}

fn dynamic(bits: &mut Bits) -> Option<(Huffman, Huffman)> {
    const ORDER: [usize; 19] = [
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
    ];
    let nlen = bits.need(5)? as usize + 257;
    let ndist = bits.need(5)? as usize + 1;
    let ncode = bits.need(4)? as usize + 4;
    if nlen > 286 || ndist > 30 {
        return None;
    }
    let mut lengths = [0u8; 320];
    for &slot in &ORDER[..ncode] {
        lengths[slot] = bits.need(3)? as u8;
    }
    let code = Huffman::new(&lengths[..19])?;
    let mut index = 0;
    lengths = [0u8; 320];
    while index < nlen + ndist {
        let symbol = code.decode(bits)?;
        let (value, repeat) = match symbol {
            0..=15 => (symbol as u8, 1),
            16 => (
                *lengths.get(index.checked_sub(1)?)?,
                3 + bits.need(2)? as usize,
            ),
            17 => (0, 3 + bits.need(3)? as usize),
            18 => (0, 11 + bits.need(7)? as usize),
            _ => return None,
        };
        if index + repeat > nlen + ndist {
            return None;
        }
        lengths[index..index + repeat].fill(value);
        index += repeat;
    }
    if lengths[256] == 0 {
        return None;
    }
    Some((
        Huffman::new(&lengths[..nlen])?,
        Huffman::new(&lengths[nlen..nlen + ndist])?,
    ))
}

/// Decode a raw DEFLATE stream; returns the output and the number of input bytes used.
fn inflate_raw(data: &[u8], limit: usize) -> Option<(Vec<u8>, usize)> {
    let mut bits = Bits {
        data,
        pos: 0,
        bit: 0,
        held: 0,
    };
    let mut out = Vec::new();
    out.try_reserve(limit.min(data.len().saturating_mul(4)))
        .ok()?;
    loop {
        let last = bits.need(1)?;
        match bits.need(2)? {
            0 => {
                bits.align();
                let header = data.get(bits.pos..bits.pos.checked_add(4)?)?;
                let len = u16::from_le_bytes([header[0], header[1]]);
                if len != !u16::from_le_bytes([header[2], header[3]]) {
                    return None;
                }
                bits.pos += 4;
                let block = data.get(bits.pos..bits.pos.checked_add(usize::from(len))?)?;
                if block.len() > limit - out.len() {
                    return None;
                }
                out.extend_from_slice(block);
                bits.pos += block.len();
            }
            1 => {
                let (lit, dist) = fixed_lengths();
                codes(
                    &mut bits,
                    &mut out,
                    &Huffman::new(&lit)?,
                    &Huffman::new(&dist)?,
                    limit,
                )?;
            }
            2 => {
                let (lit, dist) = dynamic(&mut bits)?;
                codes(&mut bits, &mut out, &lit, &dist, limit)?;
            }
            _ => return None,
        }
        if last == 1 {
            return Some((out, bits.pos));
        }
    }
}

/// Adler-32 of RFC 1950, the checksum of a zlib stream.
pub(crate) fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &byte in chunk {
            a += u32::from(byte);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    (b << 16) | a
}

/// Decode a zlib stream of at most `limit` output bytes. Preset dictionaries are refused.
pub fn inflate(data: &[u8], limit: usize) -> Option<Vec<u8>> {
    let &[cmf, flg, ..] = data else { return None };
    if cmf & 0x0f != 8
        || cmf >> 4 > 7
        || (u16::from(cmf) << 8 | u16::from(flg)) % 31 != 0
        || flg & 0x20 != 0
    {
        return None;
    }
    let (out, used) = inflate_raw(&data[2..], limit)?;
    let tail = data.get(2 + used..2 + used + 4)?;
    (u32::from_be_bytes([tail[0], tail[1], tail[2], tail[3]]) == adler32(&out)).then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct BitWriter {
        out: Vec<u8>,
        bit: u32,
        held: u32,
    }

    impl BitWriter {
        fn put(&mut self, value: u32, n: u32) {
            self.bit |= value << self.held;
            self.held += n;
            while self.held >= 8 {
                self.out.push(self.bit as u8);
                self.bit >>= 8;
                self.held -= 8;
            }
        }

        /// Huffman codes are sent most significant bit first.
        fn code(&mut self, code: u32, len: u32) {
            let reversed = code.reverse_bits() >> (32 - len);
            self.put(reversed, len);
        }

        fn literal(&mut self, symbol: u16) {
            let s = u32::from(symbol);
            match s {
                0..=143 => self.code(0x30 + s, 8),
                144..=255 => self.code(0x190 + s - 144, 9),
                256..=279 => self.code(s - 256, 7),
                _ => self.code(0xc0 + s - 280, 8),
            }
        }
    }

    /// Compress with one fixed-Huffman block and a hash-chain LZ77 matcher. Any zlib
    /// decoder reads the result; it is smaller than the input for repetitive data only.
    fn deflate(data: &[u8]) -> Vec<u8> {
        const WINDOW: usize = 32768;
        const HASH: usize = 1 << 15;
        let mut w = BitWriter {
            out: vec![0x78, 0x01],
            bit: 0,
            held: 0,
        };
        w.put(1, 1);
        w.put(1, 2);
        let mut head = vec![usize::MAX; HASH];
        let mut prev = vec![usize::MAX; data.len()];
        let hash = |i: usize| -> usize {
            let v = u32::from(data[i]) | u32::from(data[i + 1]) << 8 | u32::from(data[i + 2]) << 16;
            (v.wrapping_mul(2654435761) >> 17) as usize & (HASH - 1)
        };
        let mut i = 0;
        while i < data.len() {
            let mut best = (0usize, 0usize);
            if i + 3 <= data.len() {
                let h = hash(i);
                let mut candidate = head[h];
                let mut tries = 64;
                while candidate != usize::MAX && i - candidate <= WINDOW && tries > 0 {
                    let max = (data.len() - i).min(258);
                    let len = (0..max)
                        .take_while(|&k| data[candidate + k] == data[i + k])
                        .count();
                    if len > best.0 {
                        best = (len, i - candidate);
                    }
                    candidate = prev[candidate];
                    tries -= 1;
                }
                prev[i] = head[h];
                head[h] = i;
            }
            if best.0 >= 3 {
                let (len, dist) = best;
                let l = LENGTH_BASE
                    .iter()
                    .rposition(|&b| usize::from(b) <= len)
                    .unwrap_or(0);
                w.literal(257 + l as u16);
                w.put(
                    (len - usize::from(LENGTH_BASE[l])) as u32,
                    u32::from(LENGTH_EXTRA[l]),
                );
                let d = DIST_BASE
                    .iter()
                    .rposition(|&b| usize::from(b) <= dist)
                    .unwrap_or(0);
                w.code(d as u32, 5);
                w.put(
                    (dist - usize::from(DIST_BASE[d])) as u32,
                    u32::from(DIST_EXTRA[d]),
                );
                (i + 1..i + len)
                    .take_while(|&k| k + 3 <= data.len())
                    .for_each(|k| {
                        let h = hash(k);
                        prev[k] = head[h];
                        head[h] = k;
                    });
                i += len;
            } else {
                w.literal(u16::from(data[i]));
                i += 1;
            }
        }
        w.literal(256);
        if w.held > 0 {
            w.out.push(w.bit as u8);
        }
        w.out.extend(adler32(data).to_be_bytes());
        w.out
    }

    #[test]
    fn round_trip_and_limits() {
        let mut data = Vec::new();
        for i in 0..5000u32 {
            data.extend((i % 97).to_le_bytes());
        }
        let z = deflate(&data);
        assert!(z.len() < data.len() / 4);
        assert_eq!(inflate(&z, data.len()).unwrap(), data);
        assert!(inflate(&z, data.len() - 1).is_none());
        assert_eq!(inflate(&deflate(&[]), 0).unwrap(), Vec::<u8>::new());
        let mut bad = z.clone();
        *bad.last_mut().unwrap() ^= 1;
        assert!(inflate(&bad, data.len()).is_none());
        for n in 0..z.len() {
            assert!(inflate(&z[..n], data.len()).is_none());
        }
    }

    #[test]
    fn stored_and_dynamic_blocks() {
        // Python zlib.compress at level 9: a fixed-code block, a dynamic-code block of
        // b"".join(b"chrono %d hdf5 output; " % (i * i % 1000) for i in range(40)),
        // and a stored block of "abc" (level 0).
        let fixed = [
            0x78, 0xda, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x27, 0x01, 0x68, 0x03,
            0x08, 0xb1,
        ];
        assert_eq!(inflate(&fixed, 100).unwrap(), b"hello hello hello hello");
        let dynamic = [
            0x78, 0xda, 0x95, 0x92, 0x3b, 0x0e, 0xc3, 0x30, 0x0c, 0x43, 0xaf, 0xe2, 0x23, 0xc4,
            0xb2, 0xe4, 0x0f, 0x72, 0x9c, 0x04, 0x41, 0xa6, 0xba, 0x28, 0x92, 0xfb, 0x77, 0xe8,
            0x56, 0xf0, 0x0d, 0x59, 0x09, 0x82, 0xe0, 0xa3, 0xb4, 0x9d, 0x9f, 0xf9, 0x9a, 0x69,
            0x49, 0xe7, 0x7e, 0x44, 0x9a, 0xf7, 0xf5, 0xbe, 0xaf, 0x35, 0x6d, 0x3f, 0x35, 0x4b,
            0xd5, 0xa5, 0x3a, 0x74, 0x42, 0x95, 0xb2, 0x85, 0x94, 0x8b, 0x76, 0xbb, 0xce, 0xae,
            0xba, 0x48, 0xd7, 0xad, 0xf3, 0x02, 0x8c, 0x06, 0x7e, 0x77, 0x20, 0x02, 0xd2, 0x01,
            0xa8, 0xc0, 0x6a, 0x01, 0xfe, 0xae, 0xf3, 0x8b, 0x39, 0x6c, 0x06, 0x57, 0x02, 0x5e,
            0x77, 0xf0, 0x77, 0x9d, 0x1f, 0xa6, 0xfb, 0x44, 0xd3, 0xfd, 0x2b, 0xf0, 0x56, 0xf0,
            0x37, 0xc8, 0x6f, 0xd0, 0xa7, 0x43, 0xff, 0x01, 0xbc, 0x03, 0xf6, 0x81, 0x39, 0x61,
            0xfd, 0x1c, 0x0f, 0xaf, 0x0b, 0xdf, 0x50, 0xe0, 0x7b, 0xdc, 0x69, 0xfd, 0xbf, 0xf6,
            0x5f, 0x19, 0x01, 0x3b, 0xac,
        ];
        let text: Vec<u8> = (0..40)
            .flat_map(|i| format!("chrono {} hdf5 output; ", i * i % 1000).into_bytes())
            .collect();
        assert_eq!(inflate(&dynamic, 944).unwrap(), text);
        let stored = [
            0x78, 0x01, 0x01, 0x03, 0x00, 0xfc, 0xff, b'a', b'b', b'c', 0x02, 0x4d, 0x01, 0x27,
        ];
        assert_eq!(inflate(&stored, 3).unwrap(), b"abc");
        assert!(inflate(&stored, 2).is_none());
    }
}
