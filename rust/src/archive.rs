//! Shared checkpoint envelope. All integers and IEEE-754 values are little
//! endian. Counts and indices are 32-bit on both native and Wasm targets.
//! CRC-32 detects accidental damage. It does not authenticate the producer.
use crate::math::{Quat, Vec3};

const MAGIC: &[u8; 4] = b"CHRS";
const VERSION: u32 = 1;

/// CRC-32 of ISO-HDLC, as zlib and PNG chunks use it.
pub(crate) fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb88320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}

pub(crate) struct Writer(Vec<u8>);

impl Writer {
    pub(crate) fn new(kind: [u8; 4]) -> Self {
        let mut bytes = Vec::from(*MAGIC);
        bytes.extend(VERSION.to_le_bytes());
        bytes.extend(kind);
        Self(bytes)
    }
    /// Room for `bytes` more, so that a large file is not copied as it grows.
    pub(crate) fn reserve(&mut self, bytes: usize) -> Option<()> {
        self.0.try_reserve_exact(bytes).ok()
    }
    pub(crate) fn finish(mut self) -> Vec<u8> {
        self.0.extend(crc32(&self.0).to_le_bytes());
        self.0
    }
    pub(crate) fn u8(&mut self, v: u8) -> Option<()> {
        self.0.push(v);
        Some(())
    }
    pub(crate) fn bool(&mut self, v: bool) -> Option<()> {
        self.u8(v.into())
    }
    pub(crate) fn usize(&mut self, v: usize) -> Option<()> {
        self.0.extend(u32::try_from(v).ok()?.to_le_bytes());
        Some(())
    }
    pub(crate) fn bytes(&mut self, bytes: &[u8]) -> Option<()> {
        self.0.try_reserve(bytes.len().checked_add(4)?).ok()?;
        self.usize(bytes.len())?;
        self.0.extend_from_slice(bytes);
        Some(())
    }
    pub(crate) fn i64(&mut self, v: i64) -> Option<()> {
        self.0.extend(v.to_le_bytes());
        Some(())
    }
    pub(crate) fn f64(&mut self, v: f64) -> Option<()> {
        if !v.is_finite() {
            return None;
        }
        self.0.extend(v.to_le_bytes());
        Some(())
    }
    pub(crate) fn vec3(&mut self, v: Vec3) -> Option<()> {
        self.f64(v.x)?;
        self.f64(v.y)?;
        self.f64(v.z)
    }
    pub(crate) fn quat(&mut self, q: Quat) -> Option<()> {
        self.f64(q.w)?;
        self.vec3(q.vector())
    }
}

pub(crate) struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    pub(crate) fn new(bytes: &'a [u8], kind: [u8; 4]) -> Option<Self> {
        let (content, checksum) = bytes.split_at(bytes.len().checked_sub(4)?);
        let mut reader = Self(content);
        if reader.take::<4>()? != *MAGIC
            || reader.take::<4>()? != VERSION.to_le_bytes()
            || reader.take::<4>()? != kind
            || crc32(content).to_le_bytes() != checksum
        {
            return None;
        }
        Some(reader)
    }
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let v = self.0.get(..N)?.try_into().ok()?;
        self.0 = &self.0[N..];
        Some(v)
    }
    /// Whether at least `bytes` are left.
    pub(crate) fn holds(&self, bytes: usize) -> bool {
        bytes <= self.0.len()
    }
    pub(crate) fn done(&self) -> bool {
        self.0.is_empty()
    }
    pub(crate) fn u8(&mut self) -> Option<u8> {
        Some(self.take::<1>()?[0])
    }
    pub(crate) fn bool(&mut self) -> Option<bool> {
        match self.u8()? {
            0 => Some(false),
            1 => Some(true),
            _ => None,
        }
    }
    pub(crate) fn usize(&mut self) -> Option<usize> {
        usize::try_from(u32::from_le_bytes(self.take()?)).ok()
    }
    pub(crate) fn bytes(&mut self) -> Option<&'a [u8]> {
        let len = self.usize()?;
        let (bytes, rest) = self.0.split_at_checked(len)?;
        self.0 = rest;
        Some(bytes)
    }
    pub(crate) fn count(&mut self, min_record_bytes: usize) -> Option<usize> {
        let count = self.usize()?;
        (count <= self.0.len().checked_div(min_record_bytes)?).then_some(count)
    }
    pub(crate) fn i64(&mut self) -> Option<i64> {
        Some(i64::from_le_bytes(self.take()?))
    }
    pub(crate) fn f64(&mut self) -> Option<f64> {
        let v = f64::from_le_bytes(self.take()?);
        v.is_finite().then_some(v)
    }
    pub(crate) fn vec3(&mut self) -> Option<Vec3> {
        Some(Vec3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    pub(crate) fn quat(&mut self) -> Option<Quat> {
        Some(Quat::new(
            self.f64()?,
            self.f64()?,
            self.f64()?,
            self.f64()?,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_truncation_corruption_bad_tags_and_impossible_counts() {
        assert_eq!(crc32(b"123456789"), 0xcbf43926);
        let mut w = Writer::new(*b"TEST");
        w.usize(u32::MAX as usize).unwrap();
        w.u8(2).unwrap();
        let mut bytes = w.finish();
        let read = |bytes: &[u8]| Reader::new(bytes, *b"TEST").is_some();
        for end in 0..bytes.len() {
            assert!(!read(&bytes[..end]));
        }
        for i in 0..bytes.len() {
            bytes[i] ^= 1;
            assert!(!read(&bytes));
            bytes[i] ^= 1;
        }
        assert!(Reader::new(&bytes, *b"PIDS").is_none());
        let mut r = Reader::new(&bytes, *b"TEST").unwrap();
        assert!(r.count(8).is_none());
        assert!(r.bool().is_none());
        assert!(r.done());
    }
}
