// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChArchiveOutBinary and ChArchiveInBinary streams.
//!
//! Layout, as written by the C++ classes on a little-endian machine:
//! - `bool` and `char` take one byte. `int`, `unsigned int`, `float` and enums take
//!   four bytes. `double`, `size_t` and `unsigned long long` take eight bytes.
//! - `unsigned long` takes four bytes on LLP64 platforms (Windows) and eight bytes on
//!   LP64 platforms (Linux and macOS). Choose with [LongWidth]. All other widths are
//!   fixed and `size_t` is 64 bits.
//! - A string is a `size_t` length and the bytes, with no terminator. An array is a
//!   `size_t` count and the elements.
//! - A class version is an `int` that follows the first record of each class.
//! - There are no names, no header, no checksum and no padding. The reader needs the
//!   class layout, which a [Shape] describes.
//!
//! Input is untrusted. A string length or element count larger than the bytes left,
//! a truncated value, a nonfinite real number, invalid UTF-8 and unused trailing bytes
//! all cause the whole read to fail with `None`. Nothing is partly applied.

use crate::chrono_archive::{MathArchive, MathValue};
use crate::vehicle_json::{archive_binary, Object};

pub use crate::vehicle_json::archive_binary::{Kind, Shape};

/// Byte count of the C++ type `unsigned long` in the stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum LongWidth {
    /// Four bytes: Windows, the reference build.
    #[default]
    Llp64,
    /// Eight bytes: Linux and macOS.
    Lp64,
}

impl LongWidth {
    fn bytes(self) -> usize {
        match self {
            Self::Llp64 => 4,
            Self::Lp64 => 8,
        }
    }
}

/// Append values in the layout of ChArchiveOutBinary.
#[derive(Debug)]
pub struct BinaryWriter {
    bytes: Vec<u8>,
    long: LongWidth,
}

impl BinaryWriter {
    /// Largest stream the writer produces, in bytes.
    pub const MAX_BYTES: usize = 64 * 1024 * 1024;

    pub fn new(long: LongWidth) -> Self {
        Self {
            bytes: Vec::new(),
            long,
        }
    }

    fn put(&mut self, data: &[u8]) -> Option<()> {
        if self.bytes.len().checked_add(data.len())? > Self::MAX_BYTES {
            return None;
        }
        self.bytes.extend_from_slice(data);
        Some(())
    }

    pub fn bool(&mut self, v: bool) -> Option<()> {
        self.put(&[u8::from(v)])
    }

    pub fn char(&mut self, v: i8) -> Option<()> {
        self.put(&v.to_le_bytes())
    }

    pub fn i32(&mut self, v: i32) -> Option<()> {
        self.put(&v.to_le_bytes())
    }

    pub fn u32(&mut self, v: u32) -> Option<()> {
        self.put(&v.to_le_bytes())
    }

    /// `unsigned long`. Fails when the value does not fit the chosen width.
    pub fn ulong(&mut self, v: u64) -> Option<()> {
        match self.long {
            LongWidth::Llp64 => self.u32(u32::try_from(v).ok()?),
            LongWidth::Lp64 => self.u64(v),
        }
    }

    /// `size_t` or `unsigned long long`.
    pub fn u64(&mut self, v: u64) -> Option<()> {
        self.put(&v.to_le_bytes())
    }

    /// An array length or other `size_t` count.
    pub fn count(&mut self, n: usize) -> Option<()> {
        self.u64(u64::try_from(n).ok()?)
    }

    /// `float`. Nonfinite values are rejected, as in the JSON model.
    pub fn f32(&mut self, v: f32) -> Option<()> {
        v.is_finite().then_some(())?;
        self.put(&v.to_le_bytes())
    }

    /// `double`. Nonfinite values are rejected, as in the JSON model.
    pub fn f64(&mut self, v: f64) -> Option<()> {
        v.is_finite().then_some(())?;
        self.put(&v.to_le_bytes())
    }

    /// `std::string` or `const char*`: a `size_t` length and the bytes.
    pub fn string(&mut self, text: &str) -> Option<()> {
        self.count(text.len())?;
        self.put(text.as_bytes())
    }

    /// Bytes written so far.
    pub fn len(&self) -> usize {
        self.bytes.len()
    }

    /// True when nothing has been written.
    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }

    pub fn finish(self) -> Vec<u8> {
        self.bytes
    }
}

/// Read values in the layout of ChArchiveInBinary.
#[derive(Debug)]
pub struct BinaryReader<'a> {
    rest: &'a [u8],
    long: LongWidth,
}

impl<'a> BinaryReader<'a> {
    pub fn new(bytes: &'a [u8], long: LongWidth) -> Self {
        Self { rest: bytes, long }
    }

    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let (head, tail) = self.rest.split_at_checked(N)?;
        self.rest = tail;
        head.try_into().ok()
    }

    /// Bytes left to read.
    pub fn remaining(&self) -> usize {
        self.rest.len()
    }

    /// True when every byte has been read.
    pub fn done(&self) -> bool {
        self.rest.is_empty()
    }

    /// A byte other than 0 or 1 is rejected.
    pub fn bool(&mut self) -> Option<bool> {
        match self.take::<1>()?[0] {
            0 => Some(false),
            1 => Some(true),
            _ => None,
        }
    }

    pub fn char(&mut self) -> Option<i8> {
        Some(i8::from_le_bytes(self.take()?))
    }

    pub fn i32(&mut self) -> Option<i32> {
        Some(i32::from_le_bytes(self.take()?))
    }

    pub fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take()?))
    }

    pub fn ulong(&mut self) -> Option<u64> {
        match self.long.bytes() {
            4 => self.u32().map(u64::from),
            _ => self.u64(),
        }
    }

    pub fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take()?))
    }

    /// Read a `size_t` element count. Fail when the bytes left cannot hold that many
    /// records of at least `min_record_bytes` each.
    pub fn count(&mut self, min_record_bytes: usize) -> Option<usize> {
        let count = usize::try_from(self.u64()?).ok()?;
        (count <= self.rest.len().checked_div(min_record_bytes)?).then_some(count)
    }

    pub fn f32(&mut self) -> Option<f32> {
        let v = f32::from_le_bytes(self.take()?);
        v.is_finite().then_some(v)
    }

    pub fn f64(&mut self) -> Option<f64> {
        let v = f64::from_le_bytes(self.take()?);
        v.is_finite().then_some(v)
    }

    pub fn string(&mut self) -> Option<&'a str> {
        let len = self.count(1)?;
        let (head, tail) = self.rest.split_at_checked(len)?;
        self.rest = tail;
        std::str::from_utf8(head).ok()
    }
}

/// Write the JSON archive `json` as binary. `entries` names the top-level members in
/// stream order, each with its layout.
pub fn json_to_binary(entries: &[(&str, &Shape)], json: &str, long: LongWidth) -> Option<Vec<u8>> {
    archive_binary::encode(entries, &Object::parse_archive(json)?, long)
}

/// Read a binary stream into a JSON archive document with the member names in
/// `entries`.
pub fn binary_to_json(entries: &[(&str, &Shape)], bytes: &[u8], long: LongWidth) -> Option<String> {
    archive_binary::decode(entries, bytes, long)?.to_archive()
}

const D: Shape = Shape::Scalar(Kind::Double);
const V2: &str = "_version_N6chrono9ChVector2IdEE";
const V3: &str = "_version_N6chrono9ChVector3IdEE";
const Q: &str = "_version_N6chrono12ChQuaternionIdEE";
const CS: &str = "_version_N6chrono10ChCoordsysIdEE";
const F: &str = "_version_N6chrono7ChFrameIdEE";
const FM: &str = "_version_N6chrono13ChFrameMovingIdEE";
const VECTOR3: Shape = Shape::Record(&[(V3, Shape::Version(V3)), ("x", D), ("y", D), ("z", D)]);
const QUATERNION: Shape = Shape::Record(&[
    (Q, Shape::Version(Q)),
    ("e0", D),
    ("e1", D),
    ("e2", D),
    ("e3", D),
]);
const COORDSYS: Shape = Shape::Record(&[
    (CS, Shape::Version(CS)),
    ("pos", VECTOR3),
    ("rot", QUATERNION),
]);

/// ChVector2d: version, x, y.
pub static VECTOR2: Shape = Shape::Record(&[(V2, Shape::Version(V2)), ("x", D), ("y", D)]);
/// ChVector3d: version, x, y, z.
pub static VECTOR: Shape = VECTOR3;
/// ChQuaterniond: version, e0 to e3.
pub static QUAT: Shape = QUATERNION;
/// ChCoordsysd: version, pos, rot.
pub static COORDS: Shape = COORDSYS;
/// ChFramed: version, m_csys.
pub static FRAME: Shape = Shape::Record(&[(F, Shape::Version(F)), ("m_csys", COORDSYS)]);
/// ChFrameMovingd: its version, the ChFrame version and record, then the two
/// derivative coordinate systems.
pub static FRAME_MOVING: Shape = Shape::Record(&[
    (FM, Shape::Version(FM)),
    (F, Shape::Version(F)),
    ("m_csys", COORDSYS),
    ("m_csys_dt", COORDSYS),
    ("m_csys_dtdt", COORDSYS),
]);

/// The class of a [MathArchive] value, which selects its binary layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MathKind {
    Vector2,
    Vector,
    Quaternion,
    Coordsys,
    Frame,
    MovingFrame,
}

impl MathKind {
    pub fn of(value: &MathValue) -> Self {
        match value {
            MathValue::Vector2(_) => Self::Vector2,
            MathValue::Vector(_) => Self::Vector,
            MathValue::Quaternion(_) => Self::Quaternion,
            MathValue::Coordsys(_) => Self::Coordsys,
            MathValue::Frame(_) => Self::Frame,
            MathValue::MovingFrame { .. } => Self::MovingFrame,
        }
    }

    pub fn shape(self) -> &'static Shape {
        match self {
            Self::Vector2 => &VECTOR2,
            Self::Vector => &VECTOR,
            Self::Quaternion => &QUAT,
            Self::Coordsys => &COORDS,
            Self::Frame => &FRAME,
            Self::MovingFrame => &FRAME_MOVING,
        }
    }
}

/// Write one standalone math value as ChArchiveOutBinary writes `archive << CHNVP(value)`.
/// The name is not part of the stream.
pub fn encode_math(archive: &MathArchive, long: LongWidth) -> Option<Vec<u8>> {
    let shape = MathKind::of(&archive.value()).shape();
    let root = Object::parse_archive(&archive.to_json()?)?;
    archive_binary::encode(&[(archive.name(), shape)], &root, long)
}

/// Read one standalone math value of class `kind`. The name comes from the caller.
pub fn decode_math(
    name: &str,
    kind: MathKind,
    bytes: &[u8],
    long: LongWidth,
) -> Option<MathArchive> {
    let root = archive_binary::decode(&[(name, kind.shape())], bytes, long)?;
    MathArchive::parse(&root.to_archive()?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    #[test]
    fn primitives_use_the_cxx_widths() {
        let mut w = BinaryWriter::new(LongWidth::Llp64);
        w.bool(true).unwrap();
        w.char(-2).unwrap();
        w.i32(-3).unwrap();
        w.u32(4).unwrap();
        w.ulong(5).unwrap();
        w.u64(6).unwrap();
        w.f32(0.5).unwrap();
        w.f64(0.25).unwrap();
        w.string("ab").unwrap();
        let bytes = w.finish();
        assert_eq!(bytes.len(), 1 + 1 + 4 + 4 + 4 + 8 + 4 + 8 + 8 + 2);
        assert_eq!(&bytes[..2], &[1, 0xfe]);
        let mut r = BinaryReader::new(&bytes, LongWidth::Llp64);
        assert_eq!(r.bool(), Some(true));
        assert_eq!(r.char(), Some(-2));
        assert_eq!(r.i32(), Some(-3));
        assert_eq!(r.u32(), Some(4));
        assert_eq!(r.ulong(), Some(5));
        assert_eq!(r.u64(), Some(6));
        assert_eq!(r.f32(), Some(0.5));
        assert_eq!(r.f64(), Some(0.25));
        assert_eq!(r.string(), Some("ab"));
        assert!(r.done());
        let mut w = BinaryWriter::new(LongWidth::Lp64);
        w.ulong(1 << 40).unwrap();
        assert_eq!(w.finish().len(), 8);
        assert!(BinaryWriter::new(LongWidth::Llp64).ulong(1 << 40).is_none());
    }

    #[test]
    fn reader_rejects_malformed_input() {
        let mut w = BinaryWriter::new(LongWidth::Llp64);
        w.string("abc").unwrap();
        w.count(3).unwrap();
        let bytes = w.finish();
        for end in 0..bytes.len() {
            let mut r = BinaryReader::new(&bytes[..end], LongWidth::Llp64);
            let ok = r.string().is_some() && r.count(8).is_some();
            assert!(!ok, "prefix of {end} bytes");
        }
        // A count larger than the bytes left, a bad bool and invalid UTF-8.
        let huge = u64::MAX.to_le_bytes();
        assert!(BinaryReader::new(&huge, LongWidth::Llp64)
            .count(1)
            .is_none());
        assert!(BinaryReader::new(&[2], LongWidth::Llp64).bool().is_none());
        let mut bad = 1u64.to_le_bytes().to_vec();
        bad.push(0xff);
        assert!(BinaryReader::new(&bad, LongWidth::Llp64).string().is_none());
        let nan = f64::NAN.to_le_bytes();
        assert!(BinaryReader::new(&nan, LongWidth::Llp64).f64().is_none());
        assert!(BinaryWriter::new(LongWidth::Llp64)
            .f64(f64::INFINITY)
            .is_none());
    }

    #[test]
    fn vector_layout_is_version_then_three_doubles() {
        let archive =
            MathArchive::new("m_vect", MathValue::Vector(Vec3::new(0.5, 0.6, 0.7))).unwrap();
        let bytes = encode_math(&archive, LongWidth::Llp64).unwrap();
        let mut expected = 0i32.to_le_bytes().to_vec();
        for v in [0.5f64, 0.6, 0.7] {
            expected.extend(v.to_le_bytes());
        }
        assert_eq!(bytes, expected);
        let copy = decode_math("m_vect", MathKind::Vector, &bytes, LongWidth::Llp64).unwrap();
        assert_eq!(copy, archive);
        // Truncation, trailing bytes and a wrong class are rejected.
        for end in 0..bytes.len() {
            assert!(
                decode_math("m_vect", MathKind::Vector, &bytes[..end], LongWidth::Llp64).is_none()
            );
        }
        let mut longer = bytes.clone();
        longer.push(0);
        assert!(decode_math("m_vect", MathKind::Vector, &longer, LongWidth::Llp64).is_none());
        assert!(decode_math("m_vect", MathKind::Quaternion, &bytes, LongWidth::Llp64).is_none());
    }
}
