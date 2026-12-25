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
    static WRITER_SAVED: RefCell<CheckpointWriter> = RefCell::new(CheckpointWriter::default());
    static READER: RefCell<CheckpointReader> = RefCell::new(CheckpointReader::default());
    static SAVED: RefCell<CheckpointReader> = RefCell::new(CheckpointReader::default());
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

/// Replace the input buffer with `bytes` and return their length.
fn output_bytes(bytes: Vec<u8>) -> i32 {
    let n = bytes.len() as i32;
    INPUT.with(|slot| slot.replace(bytes));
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
    let sub = parse_input(false)
        .ok()
        .and_then(|block| CheckpointWriter::from_entries(block.entries().to_vec()));
    let Some(sub) = sub else { return 0 };
    WRITER.with_borrow_mut(|w| ok(w.write_block(&sub)))
}

/// Keeps a copy of the writer for `ckpt_writer_restore`, the rewind of a failed
/// `WriteIndexedBlocks` whose blocks JavaScript saves.
#[no_mangle]
pub extern "C" fn ckpt_writer_mark() {
    let copy = WRITER.with_borrow(Clone::clone);
    WRITER_SAVED.with(|slot| slot.replace(copy));
}

/// Returns the writer to the copy of `ckpt_writer_mark`.
#[no_mangle]
pub extern "C" fn ckpt_writer_restore() {
    let copy = WRITER_SAVED.with(|slot| slot.take());
    WRITER.with(|slot| slot.replace(copy));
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
    output_bytes(WRITER.with_borrow(|w| w.to_text()).into_bytes())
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
/// 3 a quaternion, 4 a vector of numbers, 5 a matrix as [rows, cols, elements], fixed to
/// `rows` by `cols` when both are 0 or more, 6 the block count of `ReadIndexedBlocks` and 7
/// the index of its next block, below `rows` objects. Returns the count of numbers written, or -1 with
/// the reader unchanged.
#[no_mangle]
pub extern "C" fn ckpt_reader_read(kind: u32, rows: i32, cols: i32) -> i32 {
    let values = READER.with_borrow_mut(|r| match kind {
        0 => r.read().map(|v| vec![v]),
        1 => r.read_int().map(|v| vec![v as f64]),
        2 => r.read_vec3().map(|v| vec![v.x, v.y, v.z]),
        3 => r.read_quat().map(|q| vec![q.w, q.x, q.y, q.z]),
        4 => r.read_values(),
        5 => {
            let fixed = (rows >= 0 && cols >= 0).then_some((rows as usize, cols as usize));
            r.read_matrix(fixed)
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
        Ok(b) => output_bytes(b),
        Err(e) => failed(e),
    }
}

/// `Read(ChCheckpointReader&)`: the nested block as a WriteBlock line in the input buffer;
/// returns its length, or -1.
#[no_mangle]
pub extern "C" fn ckpt_reader_block() -> i32 {
    match READER.with_borrow_mut(CheckpointReader::read_block) {
        Ok(block) => match CheckpointWriter::from_entries(block.entries().to_vec()) {
            Some(w) => output_bytes(w.to_text().into_bytes()),
            None => failed(CheckpointError::Malformed),
        },
        Err(e) => failed(e),
    }
}

/// Keeps a copy of the reader for `ckpt_reader_restore`, the rewind of a failed
/// `ReadIndexedBlocks` whose blocks JavaScript loads.
#[no_mangle]
pub extern "C" fn ckpt_reader_mark() {
    let copy = READER.with_borrow(Clone::clone);
    SAVED.with(|slot| slot.replace(copy));
}

/// Returns the reader to the copy of `ckpt_reader_mark`.
#[no_mangle]
pub extern "C" fn ckpt_reader_restore() {
    let copy = SAVED.with(|slot| slot.take());
    READER.with(|slot| slot.replace(copy));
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
    output_bytes(ERROR.with_borrow(|e| e.clone().into_bytes()))
}
