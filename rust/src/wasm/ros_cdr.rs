//! core::CdrWriter and core::CdrReader (crate::ros::cdr) for JavaScript: a list of typed
//! fields written to a CDR stream, or read from one, through the JSON of the INPUT
//! buffer.

use super::geometry::INPUT;
use crate::json::Value as Json;
use crate::ros::{CdrError, CdrReader, CdrWriter};

/// Largest input, bytes: the JSON tree of 2 MiB of the smallest objects takes 51 MiB of
/// Wasm memory, that of 4 MiB more than 96 MiB.
const MAX_INPUT: usize = 2 << 20;

/// Most fields of one call: 2 MiB of fields that read or write no byte would grow the
/// JSON trees of the input and of the result above 96 MiB of Wasm memory.
const MAX_FIELDS: usize = 1 << 16;

/// The `fields` list of the input, at most [MAX_FIELDS] long.
fn fields(input: &Json) -> Result<&[Json], String> {
    let fields = input
        .get("fields")
        .and_then(Json::as_array)
        .ok_or("fields is not a list")?;
    if fields.len() > MAX_FIELDS {
        return Err("a call takes at most 65536 fields".into());
    }
    Ok(fields)
}

pub(super) fn put_text(text: String) -> usize {
    let n = text.len();
    INPUT.with(|b| b.replace(text.into_bytes()));
    n
}

pub(super) fn hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(2 * bytes.len());
    for b in bytes {
        out.extend([b >> 4, b & 15].map(|d| char::from(b"0123456789abcdef"[usize::from(d)])));
    }
    out
}

pub(super) fn unhex(text: &str) -> Result<Vec<u8>, String> {
    let digits = text.as_bytes();
    if !digits.len().is_multiple_of(2) {
        return Err("hexadecimal bytes have an odd length".into());
    }
    digits
        .chunks(2)
        .map(|p| {
            std::str::from_utf8(p)
                .ok()
                .and_then(|s| u8::from_str_radix(s, 16).ok())
                .ok_or_else(|| "a byte is not hexadecimal".to_owned())
        })
        .collect()
}

fn error(e: CdrError) -> String {
    match e {
        CdrError::Short => "short",
        CdrError::Encapsulation => "encapsulation",
        CdrError::String => "string",
        CdrError::Length => "length",
    }
    .into()
}

/// An integer field value: a JSON integer or a decimal string (64-bit values).
pub(super) fn integer(v: &Json) -> Result<i128, String> {
    match v {
        Json::Int(i) => Ok(i128::from(*i)),
        Json::UInt(u) => Ok(i128::from(*u)),
        Json::Str(s) => s.parse().map_err(|_| "an integer is not decimal".into()),
        _ => Err("an integer field is not a number".into()),
    }
}

fn write(input: &Json) -> Result<String, String> {
    let mut w = if input
        .get("encapsulation")
        .and_then(Json::as_bool)
        .unwrap_or(true)
    {
        CdrWriter::new()
    } else {
        CdrWriter::without_encapsulation()
    };
    for field in fields(input)? {
        let pair = field
            .as_array()
            .filter(|p| p.len() == 2)
            .ok_or("a field is not [type, value]")?;
        let (kind, v) = (
            pair[0].as_str().ok_or("a field type is not a string")?,
            &pair[1],
        );
        macro_rules! int {
            ($t:ty, $f:ident) => {{
                let x = <$t>::try_from(integer(v)?)
                    .map_err(|_| format!("a {kind} value is out of range"))?;
                w.$f(x)
            }};
        }
        let number = || {
            v.as_f64()
                .ok_or_else(|| format!("a {kind} value is not a number"))
        };
        match kind {
            "bool" => w.bool(v.as_bool().ok_or("a bool value is not a boolean")?),
            "u8" => int!(u8, u8),
            "i8" => int!(i8, i8),
            "u16" => int!(u16, u16),
            "i16" => int!(i16, i16),
            "u32" => int!(u32, u32),
            "i32" => int!(i32, i32),
            "u64" => int!(u64, u64),
            "i64" => int!(i64, i64),
            "f32" => w.f32(number()? as f32),
            "f64" => w.f64(number()?),
            "string" => w
                .string(v.as_str().ok_or("a string value is not a string")?)
                .map_err(error)?,
            "bytes" => w.bytes(&unhex(v.as_str().ok_or("bytes are not a string")?)?),
            "blob" => w
                .blob(&unhex(v.as_str().ok_or("a blob is not a string")?)?)
                .map_err(error)?,
            "align" => {
                let n = v
                    .as_i64()
                    .filter(|n| [1, 2, 4, 8].contains(n))
                    .ok_or("align is 1, 2, 4 or 8")?;
                w.align(n as usize)
            }
            _ => return Err(format!("unknown field type {kind}")),
        }
    }
    let written = w.bytes_written();
    Ok(Json::object(vec![
        ("bytesWritten", Json::Int(written as i64)),
        ("bytes", Json::Str(hex(&w.finish()))),
    ])
    .to_text())
}

fn read(input: &Json) -> Result<String, String> {
    let bytes = unhex(
        input
            .get("bytes")
            .and_then(Json::as_str)
            .ok_or("bytes is not a string")?,
    )?;
    let mut r = if input
        .get("encapsulation")
        .and_then(Json::as_bool)
        .unwrap_or(true)
    {
        CdrReader::new(&bytes).map_err(error)?
    } else {
        CdrReader::without_encapsulation(&bytes)
    };
    let mut out = Vec::new();
    for field in fields(input)? {
        let field = field
            .as_array()
            .filter(|p| !p.is_empty())
            .ok_or("a field is not [type, ...]")?;
        let kind = field[0].as_str().ok_or("a field type is not a string")?;
        let n = || {
            field
                .get(1)
                .and_then(Json::as_i64)
                .and_then(|n| usize::try_from(n).ok())
                .ok_or("a size is missing")
        };
        let value = match kind {
            "bool" => Json::Bool(r.bool().map_err(error)?),
            "u8" => Json::Int(r.u8().map_err(error)?.into()),
            "i8" => Json::Int(r.i8().map_err(error)?.into()),
            "u16" => Json::Int(r.u16().map_err(error)?.into()),
            "i16" => Json::Int(r.i16().map_err(error)?.into()),
            "u32" => Json::Int(r.u32().map_err(error)?.into()),
            "i32" => Json::Int(r.i32().map_err(error)?.into()),
            "u64" => Json::Str(r.u64().map_err(error)?.to_string()),
            "i64" => Json::Str(r.i64().map_err(error)?.to_string()),
            "f32" => Json::Float(r.f32().map_err(error)?.into()),
            "f64" => Json::Float(r.f64().map_err(error)?),
            "string" => Json::Str(r.string().map_err(error)?),
            "stringBytes" => Json::Str(hex(r.string_bytes().map_err(error)?)),
            "bytes" => Json::Str(hex(r.take(n()?).map_err(error)?)),
            "blob" => Json::Str(hex(r.blob().map_err(error)?)),
            "skip" => {
                r.skip(n()?).map_err(error)?;
                Json::Null
            }
            "align" => {
                let a = n()
                    .ok()
                    .filter(|a| [1, 2, 4, 8].contains(a))
                    .ok_or("align is 1, 2, 4 or 8")?;
                r.align(a).map_err(error)?;
                Json::Null
            }
            _ => return Err(format!("unknown field type {kind}")),
        };
        out.push(Json::object(vec![
            ("value", value),
            ("position", Json::Int(r.position() as i64)),
            ("remaining", Json::Int(r.remaining() as i64)),
        ]));
    }
    Ok(Json::Array(out).to_text())
}

/// `op` 0 writes `{ encapsulation, fields: [[type, value]] }` and returns `{ bytesWritten,
/// bytes }` (hexadecimal); 1 reads `{ encapsulation, bytes, fields: [[type, size?]] }` and
/// returns `[{ value, position, remaining }]`. Integers of 64 bits are decimal strings;
/// `stringBytes` reads a string as the hexadecimal bytes that C++ keeps (a NUL inside, text
/// that is not UTF-8).
/// The INPUT buffer then holds the JSON result; returns its byte count, or minus the length
/// of the error text: "short", "encapsulation", "string" or "length" for a CDR error. The
/// input is at most 2 MiB with at most 65536 fields.
#[no_mangle]
pub extern "C" fn ros_cdr_run(op: u32) -> isize {
    let input = INPUT.with_borrow(|b| {
        (b.len() <= MAX_INPUT)
            .then(|| std::str::from_utf8(b).ok().and_then(Json::parse))
            .flatten()
    });
    let result = match (input, op) {
        (None, _) => Err("input is not JSON of at most 2 MiB".to_owned()),
        (Some(j), 0) => write(&j),
        (Some(j), 1) => read(&j),
        _ => Err("unknown op".to_owned()),
    };
    match result {
        Ok(text) => put_text(text) as isize,
        Err(e) => -(put_text(e) as isize),
    }
}
