// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChCheckpointBlock: the blocks of internal state that a physics item, an FEA element or an
//! FEA node writes to a checkpoint, and the one-line text form of ChCheckpointASCII
//! (WriteBlock and ParseBlock). A block is a list of entries, each a number or a sequence of
//! bytes; vectors, quaternions, matrices and nested blocks are written as their numbers, as
//! in C++. A read that does not match the next entry returns [CheckpointError] with the
//! message of the C++ exception and leaves the reader unchanged.
use crate::cxx_text;
use crate::math::{Quat, Vec3};

/// Most entries of one block, so that a parsed line stays far below the 96 MiB of one Wasm
/// call.
pub const MAX_ENTRIES: usize = 1 << 20;
/// Most bytes in the byte entries of one writer, so that its WriteBlock line stays within
/// [MAX_TEXT].
pub const MAX_BYTES: usize = 3 << 20;
/// Most bytes of the text of one block line: the line of [MAX_ENTRIES] numbers of 17 digits
/// (at most 25 characters with the space) and [MAX_BYTES] bytes as hexadecimal digits.
pub const MAX_TEXT: usize = 32 << 20;

/// ChCheckpointEntry: a number or an opaque sequence of bytes.
#[derive(Clone, Debug, PartialEq)]
pub enum CheckpointEntry {
    Number(f64),
    Bytes(Vec<u8>),
}

impl CheckpointEntry {
    fn byte_len(&self) -> usize {
        match self {
            Self::Number(_) => 0,
            Self::Bytes(b) => b.len(),
        }
    }
}

/// The failures of ChCheckpointReader and ChCheckpointASCII::ParseBlock. [std::fmt::Display]
/// gives the text of the C++ exception.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CheckpointError {
    /// `Fail(msg)`: the data does not match what is read.
    Mismatch(String),
    /// A line with fewer entries than its count.
    Truncated,
    /// A token that is neither a number nor a byte sequence, a number too large or too small for
    /// a double, or a line or count above the limits. C++ throws the exception of std::stod or
    /// std::stoi for most malformed tokens.
    Malformed,
    /// With `compiled_quirks`, a number that std::stod refuses with out_of_range: a subnormal
    /// number, or one that overflows or underflows to zero.
    OutOfRange,
}

impl std::fmt::Display for CheckpointError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Mismatch(msg) => write!(f, "Checkpoint data does not match: {msg}"),
            Self::Truncated => f.write_str("Truncated checkpoint data block"),
            Self::Malformed => f.write_str("Malformed checkpoint data block"),
            Self::OutOfRange => f.write_str("stod"),
        }
    }
}

impl CheckpointError {
    /// `ChCheckpointReader::Fail(msg)`: the error that C++ throws.
    pub fn fail(msg: &str) -> Self {
        Self::Mismatch(msg.to_owned())
    }
}

/// ChCheckpointWriter: entries in the order written. A write that would pass
/// [MAX_ENTRIES] or [MAX_BYTES] returns None and leaves the writer unchanged.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CheckpointWriter {
    entries: Vec<CheckpointEntry>,
    bytes: usize,
}

impl CheckpointWriter {
    fn room(&self, n: usize) -> Option<()> {
        (self.entries.len().checked_add(n)? <= MAX_ENTRIES).then_some(())
    }

    /// `room`, with the storage for the entries: it doubles as a Vec does, but never beyond
    /// [MAX_ENTRIES].
    fn grow(&mut self, n: usize) -> Option<()> {
        self.room(n)?;
        let (len, capacity) = (self.entries.len(), self.entries.capacity());
        if len + n > capacity {
            let wanted = (2 * capacity).clamp(len + n, MAX_ENTRIES);
            self.entries.reserve_exact(wanted - len);
        }
        Some(())
    }

    /// Remove the entries from `count` on.
    fn truncate(&mut self, count: usize) {
        let removed = self.entries.drain(count.min(self.entries.len())..);
        self.bytes -= removed.map(|e| e.byte_len()).sum::<usize>();
    }

    fn numbers(&mut self, values: &[f64]) -> Option<()> {
        self.grow(values.len())?;
        self.entries
            .extend(values.iter().map(|&v| CheckpointEntry::Number(v)));
        Some(())
    }

    /// `Write(double)`.
    pub fn write(&mut self, value: f64) -> Option<()> {
        self.numbers(&[value])
    }

    /// `Write(T)` of an integral type: stored as a double, exact below 2^53 in magnitude.
    pub fn write_int(&mut self, value: i64) -> Option<()> {
        self.write(value as f64)
    }

    /// `Write(const ChVector3d&)`: x, y and z.
    pub fn write_vec3(&mut self, v: Vec3) -> Option<()> {
        self.numbers(&[v.x, v.y, v.z])
    }

    /// `Write(const ChQuaterniond&)`: e0 to e3.
    pub fn write_quat(&mut self, q: Quat) -> Option<()> {
        self.numbers(&[q.w, q.x, q.y, q.z])
    }

    /// `Write(const std::vector<double>&)`: the size, then the elements.
    pub fn write_values(&mut self, values: &[f64]) -> Option<()> {
        self.room(values.len().checked_add(1)?)?;
        self.write(values.len() as f64)?;
        self.numbers(values)
    }

    /// `Write(const Eigen::MatrixBase&)`: rows, columns, then the elements in column-major
    /// order. None when `column_major` does not hold `rows * cols` values.
    pub fn write_matrix(&mut self, rows: usize, cols: usize, column_major: &[f64]) -> Option<()> {
        (rows.checked_mul(cols)? == column_major.len()).then_some(())?;
        self.room(column_major.len().checked_add(2)?)?;
        self.numbers(&[rows as f64, cols as f64])?;
        self.numbers(column_major)
    }

    /// `WriteBytes`.
    pub fn write_bytes(&mut self, bytes: &[u8]) -> Option<()> {
        self.room(1)?;
        let total = self
            .bytes
            .checked_add(bytes.len())
            .filter(|&t| t <= MAX_BYTES)?;
        self.grow(1)?;
        self.entries.push(CheckpointEntry::Bytes(bytes.to_vec()));
        self.bytes = total;
        Some(())
    }

    /// `Write(const ChCheckpointWriter&)`: the entry count of the block, then its entries.
    pub fn write_block(&mut self, block: &CheckpointWriter) -> Option<()> {
        self.room(block.entries.len().checked_add(1)?)?;
        let total = self
            .bytes
            .checked_add(block.bytes)
            .filter(|&t| t <= MAX_BYTES)?;
        self.grow(block.entries.len() + 1)?;
        self.write(block.entries.len() as f64)?;
        self.entries.extend_from_slice(&block.entries);
        self.bytes = total;
        Some(())
    }

    /// `Write(const ChCheckpointWriter&)` of a block given as its [Self::to_text] line, read
    /// into this writer without a copy of the block.
    pub fn write_block_text(&mut self, line: &str) -> Option<()> {
        let start = self.entries.len();
        let done = (|| {
            let (n, tokens) = block_tokens(line).ok()?;
            self.grow(n + 1)?;
            self.write(n as f64)?;
            for token in tokens {
                let entry = parse_entry(token.ok()?, false).ok()?;
                self.bytes += entry.byte_len();
                self.entries.push(entry);
                (self.bytes <= MAX_BYTES).then_some(())?;
            }
            Some(())
        })();
        if done.is_none() {
            self.truncate(start);
        }
        done
    }

    /// `WriteIndexedBlocks(n, save)`: the number of nonempty blocks, then the index and the
    /// block of each. None, with the writer unchanged, when `save` fails or a limit is passed.
    pub fn write_indexed_blocks(
        &mut self,
        n: usize,
        mut save: impl FnMut(usize, &mut CheckpointWriter) -> Option<()>,
    ) -> Option<()> {
        let mut blocks = Vec::new();
        for i in 0..n {
            let mut block = CheckpointWriter::default();
            save(i, &mut block)?;
            if !block.is_empty() {
                blocks.push((i, block));
            }
        }
        let start = self.entries.len();
        let done = self.write(blocks.len() as f64).and_then(|()| {
            blocks.iter().try_for_each(|(i, block)| {
                self.write(*i as f64)?;
                self.write_block(block)
            })
        });
        if done.is_none() {
            self.truncate(start);
        }
        done
    }

    /// Remove the entries from `count` on, the rewind of a `WriteIndexedBlocks` that failed
    /// after its first entries. None above the entry count.
    pub fn rewind(&mut self, count: usize) -> Option<()> {
        (count <= self.entries.len()).then(|| self.truncate(count))
    }

    /// `IsEmpty`.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// `GetEntries`.
    pub fn entries(&self) -> &[CheckpointEntry] {
        &self.entries
    }

    /// A writer that holds `entries`, as the blocks that ChCheckpointASCII::ParseBlock reads
    /// back; None above [MAX_ENTRIES] or [MAX_BYTES].
    pub fn from_entries(entries: Vec<CheckpointEntry>) -> Option<Self> {
        let bytes = entries.iter().try_fold(0_usize, |total, e| match e {
            CheckpointEntry::Number(_) => Some(total),
            CheckpointEntry::Bytes(b) => total.checked_add(b.len()).filter(|&t| t <= MAX_BYTES),
        })?;
        (entries.len() <= MAX_ENTRIES).then_some(Self { entries, bytes })
    }

    /// ChCheckpointASCII::WriteBlock: the entry count and each entry separated by spaces, a
    /// number with 17 significant digits, bytes as `x` and lowercase hexadecimal digits.
    /// Without the line break.
    pub fn to_text(&self) -> String {
        block_text(&self.entries)
    }
}

/// ChCheckpointASCII::WriteBlock: the entry count and each entry separated by spaces, a number
/// with 17 significant digits as the C++ stream prints it, bytes as `x` and lowercase
/// hexadecimal digits. Without the line break.
fn block_text(entries: &[CheckpointEntry]) -> String {
    // An upper bound of the length, so that the text is allocated once: a number takes at most
    // 24 characters and a space, bytes two digits each and `x` and a space.
    let bound = entries.iter().map(|e| match e {
        CheckpointEntry::Number(_) => 25,
        CheckpointEntry::Bytes(b) => 2 + 2 * b.len(),
    });
    let mut text = String::with_capacity(8 + bound.sum::<usize>());
    text.push_str(&entries.len().to_string());
    for entry in entries {
        text.push(' ');
        match entry {
            CheckpointEntry::Number(v) => text.push_str(&cxx_text::general(*v, 17)),
            CheckpointEntry::Bytes(bytes) => {
                text.push('x');
                for b in bytes {
                    const DIGITS: &[u8; 16] = b"0123456789abcdef";
                    text.push(char::from(DIGITS[usize::from(b >> 4)]));
                    text.push(char::from(DIGITS[usize::from(b & 15)]));
                }
            }
        }
    }
    text
}

/// ChCheckpointReader: reads the entries of a block in order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CheckpointReader {
    entries: Vec<CheckpointEntry>,
    pos: usize,
}

type Read<T> = Result<T, CheckpointError>;

/// The bytes of a sequence of hexadecimal digits, two for each byte.
fn hex_bytes(hex: &str) -> Read<Vec<u8>> {
    let digit = |c: u8| char::from(c).to_digit(16);
    let (pairs, []) = hex.as_bytes().as_chunks::<2>() else {
        return Err(CheckpointError::Malformed);
    };
    let bytes = pairs
        .iter()
        .map(|&[a, b]| Some((digit(a)? * 16 + digit(b)?) as u8));
    bytes
        .collect::<Option<_>>()
        .ok_or(CheckpointError::Malformed)
}

/// The number of one token; see [CheckpointReader::parse].
fn number(token: &str, compiled_quirks: bool) -> Read<f64> {
    let v: f64 = token.parse().map_err(|_| CheckpointError::Malformed)?;
    // Digits that give infinity, or a nonzero mantissa that gives zero.
    let mantissa = token.split(['e', 'E']).next().unwrap_or(token);
    let lost = (v.is_infinite() && token.bytes().any(|c| c.is_ascii_digit()))
        || (v == 0. && mantissa.bytes().any(|c| matches!(c, b'1'..=b'9')));
    if compiled_quirks && (lost || v.is_subnormal()) {
        return Err(CheckpointError::OutOfRange);
    }
    if lost {
        return Err(CheckpointError::Malformed);
    }
    Ok(v)
}

/// The entry count of a block line and its tokens, one for each counted entry.
fn block_tokens(line: &str) -> Read<(usize, impl Iterator<Item = Read<&str>>)> {
    if line.len() > MAX_TEXT {
        return Err(CheckpointError::Malformed);
    }
    let mut tokens = line.split_ascii_whitespace();
    let n: usize = match tokens.next() {
        Some(t) => t.parse().map_err(|_| CheckpointError::Malformed)?,
        None => 0,
    };
    if n > MAX_ENTRIES {
        return Err(CheckpointError::Malformed);
    }
    Ok((
        n,
        (0..n).map(move |_| tokens.next().ok_or(CheckpointError::Truncated)),
    ))
}

fn parse_entry(token: &str, compiled_quirks: bool) -> Read<CheckpointEntry> {
    Ok(match token.strip_prefix('x') {
        Some(hex) => CheckpointEntry::Bytes(hex_bytes(hex)?),
        None => CheckpointEntry::Number(number(token, compiled_quirks)?),
    })
}

impl CheckpointReader {
    /// `ChCheckpointReader(entries)`; `default()` is the empty reader of the C++ default
    /// constructor.
    pub fn new(entries: Vec<CheckpointEntry>) -> Self {
        Self { entries, pos: 0 }
    }

    /// The entries of the block.
    pub fn entries(&self) -> &[CheckpointEntry] {
        &self.entries
    }

    /// The index of the next entry.
    pub fn position(&self) -> usize {
        self.pos
    }

    /// `Next(bytes)`: the entry at `at`, checked to be bytes or a number.
    fn entry_at(&self, at: usize, bytes: bool) -> Read<&CheckpointEntry> {
        let entry = self
            .entries
            .get(at)
            .ok_or_else(|| CheckpointError::fail("not enough data"))?;
        match (entry, bytes) {
            (CheckpointEntry::Number(_), false) | (CheckpointEntry::Bytes(_), true) => Ok(entry),
            (_, true) => Err(CheckpointError::fail("expected bytes, found a number")),
            (_, false) => Err(CheckpointError::fail("expected a number, found bytes")),
        }
    }

    /// `Next(bytes)`: take the next entry, which must be bytes when `bytes` is true and a
    /// number otherwise.
    pub fn next_entry(&mut self, bytes: bool) -> Read<CheckpointEntry> {
        let entry = self.entry_at(self.pos, bytes)?.clone();
        self.pos += 1;
        Ok(entry)
    }

    /// `n` numbers from the current position, without taking them.
    fn peek(&self, n: usize) -> Read<Vec<f64>> {
        (0..n)
            .map(|k| match self.entry_at(self.pos + k, false)? {
                CheckpointEntry::Number(v) => Ok(*v),
                CheckpointEntry::Bytes(_) => unreachable!("checked to be a number"),
            })
            .collect()
    }

    fn take(&mut self, n: usize) -> Read<Vec<f64>> {
        let values = self.peek(n)?;
        self.pos += n;
        Ok(values)
    }

    /// `Read(double&)`.
    pub fn read(&mut self) -> Read<f64> {
        Ok(self.take(1)?[0])
    }

    /// `Read(T&)` of an integral type: the C++ `static_cast` of the stored double, which
    /// truncates toward zero; this conversion also saturates at the range of `i64`.
    pub fn read_int(&mut self) -> Read<i64> {
        Ok(self.read()? as i64)
    }

    /// `Read(ChVector3d&)`.
    pub fn read_vec3(&mut self) -> Read<Vec3> {
        let v = self.take(3)?;
        Ok(Vec3::new(v[0], v[1], v[2]))
    }

    /// `Read(ChQuaterniond&)`.
    pub fn read_quat(&mut self) -> Read<Quat> {
        let v = self.take(4)?;
        Ok(Quat {
            w: v[0],
            x: v[1],
            y: v[2],
            z: v[3],
        })
    }

    /// A count read as C++ reads a `size_t`; None for a count that is not a whole number
    /// from 0 to [MAX_ENTRIES].
    fn count(value: f64) -> Read<usize> {
        let ok = value >= 0. && value.fract() == 0. && value <= MAX_ENTRIES as f64;
        ok.then_some(value as usize)
            .ok_or_else(|| CheckpointError::fail("not enough data"))
    }

    /// `Read(std::vector<double>&)`: the size, then the elements.
    pub fn read_values(&mut self) -> Read<Vec<f64>> {
        let n = Self::count(self.peek(1)?[0])?;
        let values = self.peek(n + 1)?;
        self.pos += n + 1;
        Ok(values[1..].to_vec())
    }

    /// `Read(Eigen::PlainObjectBase&)`: rows, columns and the column-major elements. A dimension
    /// that is fixed at compile time in C++, such as the one column of a ChVectorDynamic, is
    /// given as `Some` and must equal the stored one.
    pub fn read_matrix(
        &mut self,
        fixed_rows: Option<usize>,
        fixed_cols: Option<usize>,
    ) -> Read<(usize, usize, Vec<f64>)> {
        let head = self.peek(2)?;
        let (rows, cols) = (Self::count(head[0])?, Self::count(head[1])?);
        if fixed_rows.is_some_and(|f| f != rows) || fixed_cols.is_some_and(|f| f != cols) {
            return Err(CheckpointError::fail("matrix dimensions do not match"));
        }
        let n = rows
            .checked_mul(cols)
            .filter(|&n| n <= MAX_ENTRIES)
            .ok_or_else(|| CheckpointError::fail("not enough data"))?;
        let values = self.peek(n + 2)?;
        self.pos += n + 2;
        Ok((rows, cols, values[2..].to_vec()))
    }

    /// `ReadBytes`.
    pub fn read_bytes(&mut self) -> Read<Vec<u8>> {
        match self.next_entry(true)? {
            CheckpointEntry::Bytes(bytes) => Ok(bytes),
            CheckpointEntry::Number(_) => unreachable!("checked to be bytes"),
        }
    }

    /// Take the nested block of the next count of entries.
    fn take_block(&mut self) -> Read<&[CheckpointEntry]> {
        let n = Self::count(self.peek(1)?[0]);
        let start = self.pos + 1;
        let n = n
            .ok()
            .filter(|&n| start + n <= self.entries.len())
            .ok_or_else(|| {
                CheckpointError::fail("nested block extends past the end of its parent block")
            })?;
        self.pos = start + n;
        Ok(&self.entries[start..start + n])
    }

    /// `Read(ChCheckpointReader&)`: the nested block of the next count of entries.
    pub fn read_block(&mut self) -> Read<CheckpointReader> {
        Ok(CheckpointReader::new(self.take_block()?.to_vec()))
    }

    /// [Self::read_block] as the line of [CheckpointWriter::to_text], without a copy of the
    /// entries.
    pub fn read_block_text(&mut self) -> Read<String> {
        self.take_block().map(block_text)
    }

    /// Return to an earlier position, the rewind of a `ReadIndexedBlocks` that failed after its
    /// first entries. None above the current position.
    pub fn rewind(&mut self, position: usize) -> Option<()> {
        (position <= self.pos).then(|| self.pos = position)
    }

    /// `ReadIndexedBlocks(n, load)`: pass each stored block to `load` with its index, and fail
    /// for an index outside `0..n` and for a block that `load` does not read to its end. On
    /// failure the reader is unchanged.
    pub fn read_indexed_blocks(
        &mut self,
        n: usize,
        mut load: impl FnMut(usize, &mut CheckpointReader) -> Read<()>,
    ) -> Read<()> {
        let start = self.pos;
        let done = (|| {
            for _ in 0..self.read_block_count()? {
                let index = self.read_block_index(n)?;
                let mut block = self.read_block()?;
                load(index, &mut block)?;
                block.check_at_end()?;
            }
            Ok(())
        })();
        if done.is_err() {
            self.pos = start;
        }
        done
    }

    /// The first step of `ReadIndexedBlocks`: the number of stored blocks.
    pub fn read_block_count(&mut self) -> Read<usize> {
        let blocks = Self::count(self.peek(1)?[0])?;
        self.pos += 1;
        Ok(blocks)
    }

    /// The step of `ReadIndexedBlocks` before each block: its object index, which must be in
    /// `0..n`. On failure the reader is unchanged.
    pub fn read_block_index(&mut self, n: usize) -> Read<usize> {
        // The C++ size_t conversion truncates toward zero.
        let stored = self.peek(1)?[0];
        let index = stored as usize;
        if !(stored >= 0. && index < n) {
            let text = if stored >= 0. {
                index.to_string()
            } else {
                cxx_text::general(stored, 6)
            };
            return Err(CheckpointError::fail(&format!(
                "block index {text} out of range ({n} objects)"
            )));
        }
        self.pos += 1;
        Ok(index)
    }

    /// `IsAtEnd`.
    pub fn is_at_end(&self) -> bool {
        self.pos == self.entries.len()
    }

    /// `CheckAtEnd`.
    pub fn check_at_end(&self) -> Read<()> {
        if self.is_at_end() {
            Ok(())
        } else {
            Err(CheckpointError::fail("unread data left in block"))
        }
    }

    /// ChCheckpointASCII::ParseBlock: the reader of a line that [CheckpointWriter::to_text]
    /// wrote. Tokens after the counted entries are ignored, as in C++. A subnormal number is
    /// read back exactly, as the comment "write enough digits for doubles to be read back
    /// exactly" of ChCheckpointASCII.cpp:112 states; with `compiled_quirks` it fails as the
    /// std::stod of ChCheckpointASCII.cpp:219 does. A count or token that is not one that WriteBlock
    /// writes gives [CheckpointError::Malformed], also where C++ reads a part of it: a number with
    /// other characters after it, one too large or too small for a double, a byte sequence of odd
    /// length or with a character that is not a hexadecimal digit, and a line above [MAX_TEXT]
    /// bytes.
    pub fn parse(line: &str, compiled_quirks: bool) -> Read<CheckpointReader> {
        let (n, tokens) = block_tokens(line)?;
        let mut entries = Vec::with_capacity(n);
        for token in tokens {
            entries.push(parse_entry(token?, compiled_quirks)?);
        }
        Ok(CheckpointReader::new(entries))
    }
}
