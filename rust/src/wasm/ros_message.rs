//! core::Schema, core::MessageBuilder and core::MessageReader (crate::ros) for JavaScript:
//! a message type described or decoded, a message built by a list of calls, and the fields
//! of a message read by a list of calls, through the JSON of the INPUT buffer.

use super::geometry::INPUT;
use super::ros_cdr::{hex, integer, put_text, unhex};
use crate::json::Value as Json;
use crate::ros::{FieldError, FieldRecord, Kind, MessageBuilder, MessageReader};
use crate::ros::{Schema, SchemaBuilder, Shape};
use std::sync::Arc;

/// Largest input, bytes.
const MAX_INPUT: usize = 1 << 20;
/// Largest message written, bytes: an unset fixed array takes its whole size.
const MAX_MESSAGE: usize = 4 << 20;
/// Most bytes of values and error texts of one result.
const MAX_RESULT: usize = 8 << 20;
/// Most field names compared, and most bytes walked by the getters, in one call.
const MAX_WORK: usize = 1 << 28;

fn text(e: FieldError) -> String {
    e.to_string()
}

fn field<'a>(v: &'a Json, key: &str) -> Result<&'a Json, String> {
    v.get(key).ok_or_else(|| format!("{key} is missing"))
}

fn string<'a>(v: &'a Json, what: &str) -> Result<&'a str, String> {
    v.as_str().ok_or_else(|| format!("{what} is not a string"))
}

fn list<'a>(v: &'a Json, key: &str) -> Result<&'a [Json], String> {
    field(v, key)?
        .as_array()
        .ok_or_else(|| format!("{key} is not a list"))
}

fn whole<T: TryFrom<i128>>(v: &Json, what: &str) -> Result<T, String> {
    T::try_from(integer(v)?).map_err(|_| format!("{what} is out of range"))
}

/// A number, or its text ("NaN", "Infinity") for a value that JSON cannot hold.
fn number(v: &Json) -> Result<f64, String> {
    v.as_f64()
        .or_else(|| v.as_str().and_then(|s| s.parse().ok()))
        .ok_or_else(|| "a value is not a number".to_owned())
}

fn from_number(v: f64) -> Json {
    if v.is_finite() {
        Json::Float(v)
    } else if v.is_nan() {
        Json::Str("NaN".into())
    } else {
        Json::Str(if v > 0. { "Infinity" } else { "-Infinity" }.into())
    }
}

/// The code of a kind from its name ("float64", "message") or its number.
fn kind_code(v: &Json) -> Result<u8, String> {
    match v {
        Json::Str(name) => std::iter::once(Kind::Msg(0))
            .chain((1..16).filter_map(Kind::from_code))
            .find(|k| k.name() == name)
            .map(Kind::code)
            .ok_or_else(|| format!("unknown field kind {name}")),
        v => whole(v, "a field kind"),
    }
}

fn build_schema(input: &Json) -> Result<Schema, String> {
    if let Some(name) = input.get("type") {
        let name = string(name, "type")?;
        return Schema::standard()
            .rooted(name)
            .ok_or_else(|| text(FieldError::UnknownType(name.to_owned())));
    }
    if let Some(blob) = input.get("blob") {
        return Schema::decode_blob(&unhex(string(blob, "blob")?)?).map_err(text);
    }
    let mut b = SchemaBuilder::new();
    for t in list(input, "types")? {
        let index = b
            .add_type(string(field(t, "name")?, "a type name")?)
            .map_err(text)?;
        for f in list(t, "fields")? {
            let or = |key: &str, default: i64| f.get(key).cloned().unwrap_or(Json::Int(default));
            let record = FieldRecord {
                name: string(field(f, "name")?, "a field name")?.to_owned(),
                kind: kind_code(field(f, "kind")?)?,
                array_kind: whole(&or("arrayKind", 0), "arrayKind")?,
                array_size: whole(&or("arraySize", 0), "arraySize")?,
                nested_type: whole(&or("nestedType", -1), "nestedType")?,
            };
            b.add_field(index, record).map_err(text)?;
        }
    }
    let root = input.get("root").cloned().unwrap_or(Json::Int(0));
    b.finalize(whole(&root, "root")?).map_err(text)
}

fn describe(schema: &Schema) -> Result<String, String> {
    let types: Vec<_> = (0..schema.type_count())
        .map(|i| schema.type_def(i))
        .collect();
    let printed: usize = types
        .iter()
        .flat_map(|t| &t.fields)
        .map(|f| match f.kind {
            Kind::Msg(i) => types[i].name.len(),
            _ => 0,
        })
        .sum();
    if printed > MAX_RESULT {
        return Err("the text of the schema is too large".into());
    }
    let listed = types.iter().map(|t| {
        let fields = t.fields.iter().map(|f| {
            let (array_kind, size) = match f.shape {
                Shape::Single => (0, 0),
                Shape::Array(n) => (1, n),
                Shape::Sequence(Some(n)) => (2, n),
                Shape::Sequence(None) => (3, 0),
            };
            Json::object(vec![
                ("name", Json::Str(f.name.clone())),
                ("kind", Json::Str(f.kind.name().into())),
                ("arrayKind", Json::Int(array_kind)),
                ("arraySize", Json::Int(size as i64)),
                (
                    "nestedType",
                    Json::Int(match f.kind {
                        Kind::Msg(i) => i as i64,
                        _ => -1,
                    }),
                ),
            ])
        });
        Json::object(vec![
            ("name", Json::Str(t.name.clone())),
            ("fields", Json::Array(fields.collect())),
        ])
    });
    Ok(Json::object(vec![
        ("root", Json::Int(schema.root_index().unwrap_or(0) as i64)),
        ("types", Json::Array(listed.collect())),
        ("text", Json::Str(schema.to_text())),
        ("blob", Json::Str(hex(&schema.encode_blob().map_err(text)?))),
    ])
    .to_text())
}

/// The schema of a message call and the check of the names that its paths compare.
fn message_schema(input: &Json, length: usize) -> Result<Arc<Schema>, String> {
    let schema = build_schema(field(input, "schema")?)?;
    let most = (0..schema.type_count())
        .map(|i| schema.type_def(i).fields.len())
        .max()
        .unwrap_or(0);
    if length.saturating_mul(most) > MAX_WORK {
        return Err("too many calls for a type with this many fields".into());
    }
    Ok(Arc::new(schema))
}

/// Errors and values of a list of calls, limited in size.
struct Results {
    collect: bool,
    left: usize,
}

impl Results {
    fn spend(&mut self, bytes: usize) -> Result<(), String> {
        self.left = self
            .left
            .checked_sub(bytes)
            .ok_or("the result is too large")?;
        Ok(())
    }

    /// The text of a failed call when errors are collected, else the error of the run.
    fn error(&mut self, e: FieldError) -> Result<String, String> {
        let e = text(e);
        if !self.collect {
            return Err(e);
        }
        self.spend(e.len())?;
        Ok(e)
    }
}

fn call(v: &Json) -> Result<(&str, &str, &[Json]), String> {
    let words = v
        .as_array()
        .filter(|w| !w.is_empty())
        .ok_or("a call is not [name, path, ...]")?;
    let path = words.get(1).map_or(Ok(""), |p| string(p, "a path"))?;
    Ok((
        string(&words[0], "a call name")?,
        path,
        words.get(2..).unwrap_or(&[]),
    ))
}

/// Run the calls from `next` on `m` until its "up"; a nested message runs inside.
fn set(
    m: &mut MessageBuilder,
    calls: &[Json],
    next: &mut usize,
    inside: bool,
    results: &mut Results,
    errors: &mut Vec<Json>,
) -> Result<(), String> {
    while let Some(item) = calls.get(*next) {
        let index = *next;
        *next += 1;
        let (name, path, values) = call(item)?;
        let value = || values.first().ok_or_else(|| format!("{name} has no value"));
        let done = match name {
            "up" if inside => return Ok(()),
            "clear" => {
                m.clear();
                Ok(())
            }
            "nested" | "append" => {
                let inner = if name == "nested" {
                    m.nested(path)
                } else {
                    m.append(path)
                };
                match inner {
                    Ok(inner) => {
                        set(inner, calls, next, true, results, errors)?;
                        Ok(())
                    }
                    Err(e) => Err(e),
                }
            }
            "bool" => m.set_bool(path, value()?.as_bool().ok_or("a value is not a boolean")?),
            "int" => m.set_i64(path, whole(value()?, "an int value")?),
            "uint" => m.set_u64(path, whole(value()?, "a uint value")?),
            "double" => m.set_f64(path, number(value()?)?),
            "time" => m.set_time(path, number(value()?)?),
            "string" => m.set_string(path, string(value()?, "a value")?),
            "strings" => {
                let items = value()?.as_array().ok_or("a value is not a list")?;
                let items: Result<Vec<_>, _> = items.iter().map(|s| string(s, "an item")).collect();
                m.set_strings(path, &items?)
            }
            "blob" => {
                let bytes = values.get(1).ok_or("a blob is [path, count, bytes]")?;
                let bytes = unhex(string(bytes, "a blob")?)?;
                m.set_blob(path, &bytes, whole(value()?, "a count")?)
            }
            "bytes" => m.set_bytes(path, &unhex(string(value()?, "a value")?)?),
            _ => return Err(format!("unknown call {name}")),
        };
        if let Err(e) = done {
            let e = results.error(e)?;
            errors.push(Json::Array(vec![Json::Int(index as i64), Json::Str(e)]));
        }
    }
    Ok(())
}

fn results(input: &Json) -> Results {
    Results {
        collect: input
            .get("collect")
            .and_then(Json::as_bool)
            .unwrap_or(false),
        left: MAX_RESULT,
    }
}

fn encode(input: &Json, length: usize) -> Result<String, String> {
    let schema = message_schema(input, length)?;
    let mut m = MessageBuilder::root(&schema).map_err(text)?;
    let mut errors = Vec::new();
    let calls = list(input, "calls")?;
    set(
        &mut m,
        calls,
        &mut 0,
        false,
        &mut results(input),
        &mut errors,
    )?;
    let bytes = hex(&m.encode_within(MAX_MESSAGE).map_err(text)?);
    drop(m);
    Ok(Json::object(vec![
        ("bytes", Json::Str(bytes)),
        ("errors", Json::Array(errors)),
    ])
    .to_text())
}

fn get(
    m: &MessageReader,
    name: &str,
    path: &str,
    results: &mut Results,
) -> Result<Result<Json, FieldError>, String> {
    Ok(match name {
        "bool" => m.bool(path).map(Json::Bool),
        "int" => m.i64(path).map(|v| Json::Str(v.to_string())),
        "uint" => m.u64(path).map(|v| Json::Str(v.to_string())),
        "double" => m.f64(path).map(from_number),
        "time" => m.time_sec(path).map(from_number),
        "count" => m.count(path).map(|n| Json::Int(n as i64)),
        "string" => match m.string(path) {
            Ok(s) => {
                results.spend(s.len())?;
                Ok(Json::Str(s))
            }
            Err(e) => Err(e),
        },
        "strings" => match m.strings(path) {
            Ok(items) => {
                results.spend(items.iter().map(|s| s.len() + 32).sum())?;
                Ok(Json::Array(items.into_iter().map(Json::Str).collect()))
            }
            Err(e) => Err(e),
        },
        "blob" => match m.blob(path) {
            Ok(b) => {
                results.spend(2 * b.data.len())?;
                Ok(Json::object(vec![
                    ("count", Json::Int(b.count as i64)),
                    ("elementSize", Json::Int(b.element_size as i64)),
                    ("bytes", Json::Str(hex(b.data))),
                ]))
            }
            Err(e) => Err(e),
        },
        _ => return Err(format!("unknown call {name}")),
    })
}

fn read(input: &Json, length: usize) -> Result<String, String> {
    let schema = message_schema(input, length)?;
    let bytes = unhex(string(field(input, "bytes")?, "bytes")?)?;
    let calls = list(input, "calls")?;
    // Each getter walks the message from its start, and up to 65536 messages without data.
    if calls.len().saturating_mul(bytes.len() + (1 << 12)) > MAX_WORK {
        return Err("too many calls for a message of this size".into());
    }
    let mut results = results(input);
    let mut at = vec![MessageReader::new(&schema, &bytes).map_err(text)?];
    let mut out = Vec::with_capacity(calls.len());
    for item in calls {
        let (name, path, values) = call(item)?;
        let m = at.last().ok_or("up leaves the message")?;
        let value = match name {
            "up" if at.len() > 1 => {
                at.pop();
                Ok(Json::Null)
            }
            "up" => return Err("up leaves the message".into()),
            "message" => {
                let index = values.first().map_or(Ok(0), |v| whole(v, "an index"))?;
                m.message(path, index).map(|inner| {
                    at.push(inner);
                    Json::Null
                })
            }
            _ => get(m, name, path, &mut results)?,
        };
        out.push(match value {
            Ok(v) => v,
            Err(e) => Json::object(vec![("error", Json::Str(results.error(e)?))]),
        });
    }
    Ok(Json::Array(out).to_text())
}

/// `op` 0 describes a schema, `{ types: [{ name, fields: [{ name, kind, arrayKind, arraySize,
/// nestedType }] }], root }`, `{ blob }` or `{ type }` of the standard types, and returns
/// `{ root, types, text, blob }`; 1 builds a message, `{ schema, calls, collect }`, and
/// returns `{ bytes, errors }`; 2 reads one, `{ schema, bytes, calls, collect }`, and returns
/// the list of values. A failed call ends the run, or with `collect` leaves its text and the
/// next calls go on. The INPUT buffer then holds the JSON result; returns its byte count, or
/// minus the length of the error text. The input is at most 1 MiB, a message written 4 MiB.
#[no_mangle]
pub extern "C" fn ros_message_run(op: u32) -> isize {
    let (length, input) = INPUT.with_borrow(|b| {
        let parse = || std::str::from_utf8(b).ok().and_then(Json::parse);
        (b.len(), (b.len() <= MAX_INPUT).then(parse).flatten())
    });
    let result = match (input, op) {
        (None, _) => Err("input is not JSON of at most 1 MiB".to_owned()),
        (Some(j), 0) => build_schema(&j).and_then(|s| describe(&s)),
        (Some(j), 1) => encode(&j, length),
        (Some(j), 2) => read(&j, length),
        _ => Err("unknown op".to_owned()),
    };
    match result {
        Ok(text) => put_text(text) as isize,
        Err(e) => -(put_text(e) as isize),
    }
}
