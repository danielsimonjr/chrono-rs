//! CDR (XCDR1, little endian) with the 4-byte encapsulation header, as in
//! `core/ChROSCdr`. Alignment counts from the first byte after the header.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CdrError {
    /// The data ends inside a value.
    Short,
    /// The encapsulation header is not CDR little endian.
    Encapsulation,
    /// A string to write with a NUL inside, a string read without its NUL, or one read
    /// as a Rust string that is not UTF-8.
    String,
    /// A length that cannot fit the data or the length field.
    Length,
}

const ENCAPSULATION: [u8; 4] = [0, 1, 0, 0];

/// Appends values to a buffer that starts with the encapsulation header.
#[derive(Debug, Clone)]
pub struct CdrWriter {
    out: Vec<u8>,
    origin: usize,
}

impl Default for CdrWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl CdrWriter {
    pub fn new() -> Self {
        Self {
            out: ENCAPSULATION.to_vec(),
            origin: 4,
        }
    }

    /// `CdrWriter(out, false)`: a body without the encapsulation header, aligned from its
    /// first byte.
    pub fn without_encapsulation() -> Self {
        Self {
            out: Vec::new(),
            origin: 0,
        }
    }

    pub fn align(&mut self, alignment: usize) {
        let padded = (self.out.len() - self.origin).next_multiple_of(alignment) + self.origin;
        self.out.resize(padded, 0);
    }

    /// `BytesWritten()`: the bytes written, the encapsulation header included.
    pub fn bytes_written(&self) -> usize {
        self.out.len()
    }

    fn scalar<const N: usize>(&mut self, bytes: [u8; N]) {
        self.align(N);
        self.out.extend(bytes);
    }

    pub fn bool(&mut self, v: bool) {
        self.out.push(u8::from(v));
    }
    pub fn u8(&mut self, v: u8) {
        self.out.push(v);
    }
    pub fn i8(&mut self, v: i8) {
        self.out.push(v as u8);
    }
    pub fn u16(&mut self, v: u16) {
        self.scalar(v.to_le_bytes());
    }
    pub fn i16(&mut self, v: i16) {
        self.scalar(v.to_le_bytes());
    }
    pub fn u32(&mut self, v: u32) {
        self.scalar(v.to_le_bytes());
    }
    pub fn i32(&mut self, v: i32) {
        self.scalar(v.to_le_bytes());
    }
    pub fn u64(&mut self, v: u64) {
        self.scalar(v.to_le_bytes());
    }
    pub fn i64(&mut self, v: i64) {
        self.scalar(v.to_le_bytes());
    }
    pub fn f32(&mut self, v: f32) {
        self.scalar(v.to_le_bytes());
    }
    pub fn f64(&mut self, v: f64) {
        self.scalar(v.to_le_bytes());
    }

    /// Length (with the NUL), the bytes and the NUL. A NUL inside is refused.
    pub fn string(&mut self, v: &str) -> Result<(), CdrError> {
        if v.contains('\0') {
            return Err(CdrError::String);
        }
        let length = u32::try_from(v.len() + 1).map_err(|_| CdrError::Length)?;
        self.u32(length);
        self.out.extend(v.as_bytes());
        self.out.push(0);
        Ok(())
    }

    /// Raw bytes with no alignment and no length.
    pub fn bytes(&mut self, v: &[u8]) {
        self.out.extend(v);
    }

    /// `n` zero bytes.
    pub fn zeros(&mut self, n: usize) {
        self.out.resize(self.out.len() + n, 0);
    }

    /// `WriteBlob`: a uint32 length, then the bytes.
    pub fn blob(&mut self, v: &[u8]) -> Result<(), CdrError> {
        self.u32(u32::try_from(v.len()).map_err(|_| CdrError::Length)?);
        self.bytes(v);
        Ok(())
    }

    pub fn finish(self) -> Vec<u8> {
        self.out
    }
}

/// Reads values with bounds checks.
#[derive(Debug, Clone)]
pub struct CdrReader<'a> {
    data: &'a [u8],
    pos: usize,
    origin: usize,
}

impl<'a> CdrReader<'a> {
    pub fn new(data: &'a [u8]) -> Result<Self, CdrError> {
        if data.len() < 4 {
            return Err(CdrError::Short);
        }
        if data[..2] != ENCAPSULATION[..2] {
            return Err(CdrError::Encapsulation);
        }
        Ok(Self {
            data,
            pos: 4,
            origin: 4,
        })
    }

    /// `CdrReader(data, size, false)`: a body without the encapsulation header.
    pub fn without_encapsulation(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            origin: 0,
        }
    }

    /// `Position()`: the bytes read, the encapsulation header included.
    pub fn position(&self) -> usize {
        self.pos
    }

    /// `Skip(size)`.
    pub fn skip(&mut self, n: usize) -> Result<(), CdrError> {
        self.take(n).map(|_| ())
    }

    /// `ReadBlob`: a uint32 length, then the bytes.
    pub fn blob(&mut self) -> Result<&'a [u8], CdrError> {
        let n = self.u32()? as usize;
        self.take(n)
    }

    pub fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    pub fn align(&mut self, alignment: usize) -> Result<(), CdrError> {
        let target = (self.pos - self.origin).next_multiple_of(alignment) + self.origin;
        if target > self.data.len() {
            return Err(CdrError::Short);
        }
        self.pos = target;
        Ok(())
    }

    pub fn take(&mut self, n: usize) -> Result<&'a [u8], CdrError> {
        let end = self.pos.checked_add(n).ok_or(CdrError::Length)?;
        let slice = self.data.get(self.pos..end).ok_or(CdrError::Short)?;
        self.pos = end;
        Ok(slice)
    }

    fn scalar<const N: usize>(&mut self) -> Result<[u8; N], CdrError> {
        self.align(N)?;
        let mut out = [0u8; N];
        out.copy_from_slice(self.take(N)?);
        Ok(out)
    }

    pub fn bool(&mut self) -> Result<bool, CdrError> {
        Ok(self.take(1)?[0] != 0)
    }
    pub fn u8(&mut self) -> Result<u8, CdrError> {
        Ok(self.take(1)?[0])
    }
    pub fn i8(&mut self) -> Result<i8, CdrError> {
        Ok(self.take(1)?[0] as i8)
    }
    pub fn u16(&mut self) -> Result<u16, CdrError> {
        Ok(u16::from_le_bytes(self.scalar()?))
    }
    pub fn i16(&mut self) -> Result<i16, CdrError> {
        Ok(i16::from_le_bytes(self.scalar()?))
    }
    pub fn u32(&mut self) -> Result<u32, CdrError> {
        Ok(u32::from_le_bytes(self.scalar()?))
    }
    pub fn i32(&mut self) -> Result<i32, CdrError> {
        Ok(i32::from_le_bytes(self.scalar()?))
    }
    pub fn u64(&mut self) -> Result<u64, CdrError> {
        Ok(u64::from_le_bytes(self.scalar()?))
    }
    pub fn i64(&mut self) -> Result<i64, CdrError> {
        Ok(i64::from_le_bytes(self.scalar()?))
    }
    pub fn f32(&mut self) -> Result<f32, CdrError> {
        Ok(f32::from_le_bytes(self.scalar()?))
    }
    pub fn f64(&mut self) -> Result<f64, CdrError> {
        Ok(f64::from_le_bytes(self.scalar()?))
    }

    /// `ReadString` as bytes: the text before the last NUL, a NUL inside included. A length
    /// of 0 reads as the empty string, as in C++. A string whose last byte is not NUL is
    /// refused with the position after the length, as the C++ reader throws.
    pub fn string_bytes(&mut self) -> Result<&'a [u8], CdrError> {
        let length = self.u32()? as usize;
        if length == 0 {
            return Ok(&[]);
        }
        let start = self.pos;
        let bytes = self.take(length)?;
        match bytes.split_last() {
            Some((0, text)) => Ok(text),
            _ => {
                self.pos = start;
                Err(CdrError::String)
            }
        }
    }

    /// `ReadString` as a Rust string: [CdrReader::string_bytes], a NUL inside included.
    /// Text that is not UTF-8, which C++ keeps as bytes, has no `String`: it is refused
    /// with the position unchanged.
    pub fn string(&mut self) -> Result<String, CdrError> {
        let start = self.pos;
        let bytes = self.string_bytes()?;
        match std::str::from_utf8(bytes) {
            Ok(text) => Ok(text.to_owned()),
            Err(_) => {
                self.pos = start;
                Err(CdrError::String)
            }
        }
    }
}
