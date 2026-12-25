//! ChCheckpointWriter, ChCheckpointReader and the block lines of ChCheckpointASCII for
//! JavaScript: one writer and one reader per module. Numbers come from and go to the shared
//! number buffer, bytes and block lines through the shared input buffer. A rejected call
//! returns 0 or -1 and leaves the writer and the reader unchanged; `ckpt_error` gives the
//! message of the last failed read.
use super::geometry::{DATA, INPUT};
use crate::chrono_io::checkpoint_block::{
    CheckpointError, CheckpointReader, CheckpointWriter, MAX_ENTRIES,
};
use crate::math::{Quat, Vec3};
use std::cell::RefCell;

thread_local! {
    static WRITER: RefCell<CheckpointWriter> = RefCell::new(CheckpointWriter::default());
    static READER: RefCell<CheckpointReader> = RefCell::new(CheckpointReader::default());
    static ERROR: RefCell<String> = const { RefCell::new(String::new()) };
}

fn ok(done: Option<()>) -> u32 {
    u32::from(done.is_some())
}

/// `parse` of the text in the input buffer, without a copy of it.
fn parse_input(compiled_quirks: bool) -> Result<CheckpointReader, CheckpointError> {
    INPUT.with_borrow(|b| match std::str::from_utf8(b) {
        Ok(text) => CheckpointReader::parse(text, compiled_quirks),
        Err(_) => Err(CheckpointError::Malformed),
    })
}

/// Replace the input buffer with the bytes that `make` gives, and return their length. The old
/// content is freed first, so that the two are never held together.
fn output_bytes(make: impl FnOnce() -> Vec<u8>) -> i32 {
    INPUT.take();
    let bytes = make();
    let n = bytes.len() as i32;
    INPUT.set(bytes);
    n
}

fn failed(e: CheckpointError) -> i32 {
    ERROR.with(|slot| slot.replace(e.to_string()));
    -1
}

/// Empties the writer.
#[no_mangle]
pub extern "C" fn ckpt_writer_reset() {
    WRITER.with(|w| w.replace(CheckpointWriter::default()));
}

/// `Write(double)`. Returns 1, or 0 at the entry limit.
#[no_mangle]
pub extern "C" fn ckpt_writer_number(value: f64) -> u32 {
    WRITER.with_borrow_mut(|w| ok(w.write(value)))
}

/// `Write(const ChVector3d&)`.
#[no_mangle]
pub extern "C" fn ckpt_writer_vec3(x: f64, y: f64, z: f64) -> u32 {
    WRITER.with_borrow_mut(|w| ok(w.write_vec3(Vec3::new(x, y, z))))
}

/// `Write(const ChQuaterniond&)`, not normalized.
#[no_mangle]
pub extern "C" fn ckpt_writer_quat(e0: f64, e1: f64, e2: f64, e3: f64) -> u32 {
    let q = Quat {
        w: e0,
        x: e1,
        y: e2,
        z: e3,
    };
    WRITER.with_borrow_mut(|w| ok(w.write_quat(q)))
}

/// `Write(const std::vector<double>&)` of the number buffer.
#[no_mangle]
pub extern "C" fn ckpt_writer_values() -> u32 {
    DATA.with_borrow(|values| WRITER.with_borrow_mut(|w| ok(w.write_values(values))))
}

/// `Write(const Eigen::MatrixBase&)` of the column-major elements in the number buffer.
#[no_mangle]
pub extern "C" fn ckpt_writer_matrix(rows: u32, cols: u32) -> u32 {
    DATA.with_borrow(|values| {
        WRITER.with_borrow_mut(|w| ok(w.write_matrix(rows as usize, cols as usize, values)))
    })
}

/// `WriteBytes` of the input buffer.
#[no_mangle]
pub extern "C" fn ckpt_writer_bytes() -> u32 {
    INPUT.with_borrow(|b| WRITER.with_borrow_mut(|w| ok(w.write_bytes(b))))
}

/// `Write(const ChCheckpointWriter&)` of a block given as its WriteBlock line in the input
/// buffer.
#[no_mangle]
pub extern "C" fn ckpt_writer_block() -> u32 {
    INPUT.with_borrow(|b| {
        let line = std::str::from_utf8(b).ok();
        WRITER.with_borrow_mut(|w| ok(line.and_then(|l| w.write_block_text(l))))
    })
}

/// Removes the entries from `count` on, the rewind of a failed `WriteIndexedBlocks` whose
/// blocks JavaScript saves. Returns 0 above the entry count.
#[no_mangle]
pub extern "C" fn ckpt_writer_rewind(count: u32) -> u32 {
    WRITER.with_borrow_mut(|w| ok(w.rewind(count as usize)))
}

/// Writes [entry count, is empty] into the number buffer and returns 2.
#[no_mangle]
pub extern "C" fn ckpt_writer_state() -> usize {
    let state =
        WRITER.with_borrow(|w| [w.entries().len() as f64, f64::from(u8::from(w.is_empty()))]);
    DATA.with(|d| d.replace(state.to_vec()));
    2
}

/// ChCheckpointASCII::WriteBlock of the writer, into the input buffer; returns its length.
#[no_mangle]
pub extern "C" fn ckpt_writer_text() -> i32 {
    output_bytes(|| WRITER.with_borrow(CheckpointWriter::to_text).into_bytes())
}

/// ChCheckpointASCII::ParseBlock of the line in the input buffer into the reader. Returns the
/// number of entries, or -1 with the reader unchanged.
#[no_mangle]
pub extern "C" fn ckpt_reader_open(compiled_quirks: bool) -> i32 {
    match parse_input(compiled_quirks) {
        Ok(r) => {
            let n = r.entries().len().min(MAX_ENTRIES) as i32;
            READER.with(|slot| slot.replace(r));
            n
        }
        Err(e) => failed(e),
    }
}

/// A read into the number buffer: kind 0 `Read(double&)`, 1 an integral number, 2 a vector,
/// 3 a quaternion, 4 a vector of numbers, 5 a matrix as [rows, cols, elements], with `rows` and
/// `cols` fixed where they are 0 or more, 6 the block count of `ReadIndexedBlocks` and 7 the
/// index of its next block, below `rows` objects. Returns the count of numbers written, or -1
/// with the reader unchanged.
#[no_mangle]
pub extern "C" fn ckpt_reader_read(kind: u32, rows: i32, cols: i32) -> i32 {
    let values = READER.with_borrow_mut(|r| match kind {
        0 => r.read().map(|v| vec![v]),
        1 => r.read_int().map(|v| vec![v as f64]),
        2 => r.read_vec3().map(|v| vec![v.x, v.y, v.z]),
        3 => r.read_quat().map(|q| vec![q.w, q.x, q.y, q.z]),
        4 => r.read_values(),
        5 => {
            let fixed = |n: i32| usize::try_from(n).ok();
            r.read_matrix(fixed(rows), fixed(cols))
                .map(|(m, n, v)| [&[m as f64, n as f64][..], &v].concat())
        }
        6 => r.read_block_count().map(|n| vec![n as f64]),
        7 if rows >= 0 => r.read_block_index(rows as usize).map(|i| vec![i as f64]),
        _ => Err(CheckpointError::Malformed),
    });
    match values {
        Ok(v) => {
            let n = v.len() as i32;
            DATA.with(|d| d.replace(v));
            n
        }
        Err(e) => failed(e),
    }
}

/// `ReadBytes` into the input buffer; returns their length, or -1.
#[no_mangle]
pub extern "C" fn ckpt_reader_bytes() -> i32 {
    match READER.with_borrow_mut(CheckpointReader::read_bytes) {
        Ok(b) => output_bytes(|| b),
        Err(e) => failed(e),
    }
}

/// `Read(ChCheckpointReader&)`: the nested block as a WriteBlock line in the input buffer;
/// returns its length, or -1.
#[no_mangle]
pub extern "C" fn ckpt_reader_block() -> i32 {
    // The text of a refused block is empty; that of a block has at least its count.
    let mut error = None;
    let n = output_bytes(|| {
        let text = READER.with_borrow_mut(CheckpointReader::read_block_text);
        text.map_err(|e| error = Some(e))
            .unwrap_or_default()
            .into_bytes()
    });
    error.map_or(n, failed)
}

/// Returns the reader to an earlier `position`, the rewind of a failed `ReadIndexedBlocks`
/// whose blocks JavaScript loads. Returns 0 above the current position.
#[no_mangle]
pub extern "C" fn ckpt_reader_rewind(position: u32) -> u32 {
    READER.with_borrow_mut(|r| ok(r.rewind(position as usize)))
}

/// Writes [position, entry count] into the number buffer and returns 2.
#[no_mangle]
pub extern "C" fn ckpt_reader_state() -> usize {
    let state = READER.with_borrow(|r| [r.position() as f64, r.entries().len() as f64]);
    DATA.with(|d| d.replace(state.to_vec()));
    2
}

/// `CheckAtEnd`: 1, or -1 with the message.
#[no_mangle]
pub extern "C" fn ckpt_reader_check() -> i32 {
    match READER.with_borrow(CheckpointReader::check_at_end) {
        Ok(()) => 1,
        Err(e) => failed(e),
    }
}

/// The message of the last failure into the input buffer; returns its length.
#[no_mangle]
pub extern "C" fn ckpt_error() -> i32 {
    output_bytes(|| ERROR.with_borrow(|e| e.clone().into_bytes()))
}
