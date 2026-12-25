//! ChClassFactory (crate::chrono_archive::ClassFactory) for JavaScript: a registry of
//! classes, each with the object of an archive model that stands for it, and the archives
//! that create objects through it.

use super::archive_model::{flag, from_hex, long_width, put};
use super::geometry::INPUT;
use crate::chrono_archive::{ClassFactory, ClassRegistration};
use crate::chrono_serialization::archive_in::{ArchiveIn, Source};
use crate::chrono_serialization::ascii::ArchiveOutAscii;
use crate::chrono_serialization::binary_out::ArchiveOutBinary;
use crate::chrono_serialization::json_out::ArchiveOutJson;
use crate::chrono_serialization::model::{Archive, NameValue, Pointer, Value};
use crate::chrono_serialization::model_json::{archive_from_value, MAX_JSON};
use crate::json::Value as Json;
use std::cell::RefCell;

/// Largest text of the model of a factory, bytes: a read holds four copies of the model.
const MAX_MODEL: usize = 1 << 20;

#[derive(Default)]
struct State {
    archive: Archive,
    factory: ClassFactory,
}

thread_local! {
    static STATE: RefCell<State> = RefCell::default();
}

fn text<'a>(input: &'a Json, key: &str) -> Result<&'a str, String> {
    input
        .get(key)
        .and_then(Json::as_str)
        .ok_or_else(|| format!("{key} is not a string"))
}

fn object(input: &Json, archive: &Archive) -> Result<usize, String> {
    input
        .get("object")
        .and_then(Json::as_i64)
        .and_then(|i| usize::try_from(i).ok())
        .filter(|i| *i < archive.objects.len())
        .ok_or_else(|| "the object does not exist".into())
}

fn class_json(class: &ClassRegistration) -> Json {
    Json::object(vec![
        ("name", Json::Str(class.name.clone())),
        ("type", Json::Str(class.type_name.clone())),
        ("version", Json::Int(class.version.into())),
        ("polymorphic", Json::Bool(class.polymorphic)),
        (
            "defaultConstructible",
            Json::Bool(class.default_constructible),
        ),
        ("isAbstract", Json::Bool(class.is_abstract)),
        (
            "archiveInConstructor",
            Json::Bool(class.archive_in_constructor),
        ),
        ("archiveIn", Json::Bool(class.archive_in)),
        (
            "archiveOutConstructor",
            Json::Bool(class.archive_out_constructor),
        ),
        ("archiveOut", Json::Bool(class.archive_out)),
        ("getTag", Json::Bool(class.get_tag)),
        ("object", Json::Int(class.object as i64)),
    ])
}

/// The registration of an object of the model, with the traits that the input gives.
fn registration(input: &Json, archive: &Archive) -> Result<ClassRegistration, String> {
    let object = object(input, archive)?;
    let mut class = match input.get("name") {
        None => ClassRegistration::of(archive, object)?,
        Some(_) => ClassRegistration::named(archive, object, text(input, "name")?)?,
    };
    for (key, trait_flag) in [
        ("polymorphic", &mut class.polymorphic),
        ("defaultConstructible", &mut class.default_constructible),
        ("isAbstract", &mut class.is_abstract),
        ("archiveInConstructor", &mut class.archive_in_constructor),
        ("archiveIn", &mut class.archive_in),
        ("archiveOutConstructor", &mut class.archive_out_constructor),
        ("archiveOut", &mut class.archive_out),
        ("getTag", &mut class.get_tag),
    ] {
        *trait_flag = flag(input, key, *trait_flag)?;
    }
    Ok(class)
}

/// ChArchiveOutJSON text, ChArchiveOutBinary stream or ChArchiveOutASCII text (`format`).
fn write(input: &Json, archive: &Archive, values: &[NameValue]) -> Result<Vec<u8>, String> {
    match text(input, "format")? {
        "json" => {
            let mut out = ArchiveOutJson::new(true);
            for v in values {
                out.write(archive, v)?;
            }
            Ok(out.finish().into_bytes())
        }
        "binary" => {
            let mut out = ArchiveOutBinary::new(long_width(input, "longBytes")?);
            for v in values {
                out.write(archive, v)?;
            }
            Ok(out.bytes().to_vec())
        }
        "ascii" => {
            let mut out = ArchiveOutAscii::new();
            for v in values {
                out.write(archive, v)?;
            }
            Ok(out.text().as_bytes().to_vec())
        }
        _ => Err("format is json, binary or ascii".into()),
    }
}

fn shared(archive: &Archive, name: &str, object: usize) -> NameValue {
    let static_type = &archive.objects[object].type_name;
    NameValue::new(name, Value::Shared(Pointer::to(object, static_type)))
}

/// The calls that read: `create`, `createFrom`, `archiveIn` and `read`. They work on a
/// copy of the model and give the text of the object.
fn read(op: &str, input: &Json, state: &State) -> Result<Vec<u8>, String> {
    let stream = match input.get("bytes") {
        None => None,
        Some(_) => Some(from_hex(text(input, "bytes")?).ok_or("bytes are not hexadecimal")?),
    };
    let source = || -> Result<Source, String> {
        Ok(match &stream {
            Some(bytes) => Source::Binary(bytes, long_width(input, "longBytes")?),
            None if flag(input, "xml", false)? => Source::Xml(text(input, "document")?),
            None => Source::Json(text(input, "document")?),
        })
    };
    let mut archive = state.archive.clone();
    let mut reader = match source() {
        Ok(Source::Binary(..)) => ArchiveIn::binary(),
        Ok(Source::Xml(_)) => ArchiveIn::xml(),
        _ => ArchiveIn::json(),
    };
    reader.factory = state.factory.clone();
    let made = match op {
        "create" => reader.create_class(&mut archive, text(input, "name")?)?,
        "createFrom" => reader.create_class_from(&mut archive, text(input, "name")?, source()?)?,
        "archiveIn" => {
            let object = object(input, &archive)?;
            reader.read_class(&mut archive, text(input, "name")?, object, source()?)?;
            object
        }
        _ => {
            let static_type = text(input, "type")?;
            let mut value = NameValue::new(
                text(input, "pointer")?,
                Value::Shared(Pointer::null(static_type)),
            );
            match source()? {
                Source::Json(t) => drop(reader.read_json(&mut archive, &mut value, t)?),
                Source::Xml(t) => drop(reader.read_xml(&mut archive, &mut value, t)?),
                Source::Binary(bytes, long) => {
                    let used = reader.read_binary(&mut archive, &mut value, bytes, long)?;
                    if used != bytes.len() {
                        return Err(format!("{} bytes follow the value", bytes.len() - used));
                    }
                }
            }
            match value.value {
                Value::Shared(Pointer {
                    target: Some(target),
                    ..
                }) => target,
                _ => return Err("the pointer is null".into()),
            }
        }
    };
    write(input, &archive, &[shared(&archive, "p", made)])
}

fn run(input: &Json, state: &mut State) -> Result<Vec<u8>, String> {
    let class_or_null =
        |class: Option<&ClassRegistration>| class.map_or(Json::Null, class_json).to_text();
    let op = text(input, "op")?;
    let answer = match op {
        "open" => {
            let (archive, _) = archive_from_value(input.get("model").ok_or("no model")?)?;
            let mut factory = ClassFactory::new();
            factory.compiled_quirks = flag(input, "compiledQuirks", false)?;
            *state = State { archive, factory };
            Json::Null.to_text()
        }
        "register" => {
            let class = registration(input, &state.archive)?;
            class_or_null(state.factory.register(class)?.as_ref())
        }
        "unregister" => class_json(&state.factory.unregister(text(input, "name")?)?).to_text(),
        "class" => class_or_null(state.factory.class(text(input, "name")?)),
        "classOfType" => class_or_null(state.factory.class_of_type(text(input, "type")?)),
        "isRegistered" => Json::Bool(state.factory.is_registered(text(input, "name")?)).to_text(),
        "isTypeRegistered" => {
            Json::Bool(state.factory.is_type_registered(text(input, "type")?)).to_text()
        }
        "classTagName" => {
            let name = state.factory.class_tag_name(text(input, "type")?)?;
            Json::Str(name.to_owned()).to_text()
        }
        "names" => {
            let names = state.factory.classes().map(|c| Json::Str(c.name.clone()));
            Json::Array(names.collect()).to_text()
        }
        "archiveOut" | "archiveOutConstructor" => {
            let name = text(input, "name")?;
            let object = &state.archive.objects[object(input, &state.archive)?];
            let values = if op == "archiveOut" {
                state.factory.archive_out(name, object)?
            } else {
                state.factory.archive_out_constructor(name, object)?
            };
            return write(input, &state.archive, values);
        }
        "write" => {
            let object = object(input, &state.archive)?;
            let value = shared(&state.archive, text(input, "pointer")?, object);
            return write(input, &state.archive, &[value]);
        }
        "create" | "createFrom" | "archiveIn" | "read" => return read(op, input, state),
        _ => return Err("no such request".into()),
    };
    Ok(answer.into_bytes())
}

/// One call of the class factory of this instance. The input buffer holds a JSON object of
/// at most 4 MiB with the call as `op`:
///
/// - `open`: `model` (see model_json; an input of at most 1 MiB) and `compiledQuirks`; the
///   factory is empty then;
/// - `register`: `object`, and optionally `name` and the traits of the class;
///   `unregister`: `name`;
/// - `class`, `classOfType`, `isRegistered`, `isTypeRegistered`, `classTagName` and
///   `names`: `name` or `type`;
/// - `archiveOut` and `archiveOutConstructor`: `name`, `object`; `write`: a shared pointer
///   named `pointer` to `object`; all in `format` json, binary or ascii;
/// - `create`: `name`; `createFrom`: `name` and a document; `archiveIn`: `name`, `object`
///   and a document; `read`: a pointer to `type` named `pointer`, and a document. The
///   document is `document` (JSON, or XML with `xml`) or `bytes` (hexadecimal, with
///   `longBytes`). The answer is the archive, in `format`, of a shared pointer `p` to the
///   object. The objects of the factory do not change.
///
/// The byte buffer then holds the answer, JSON or an archive; returns its byte count, or
/// minus the length of the error text. A refused call changes nothing.
#[no_mangle]
pub extern "C" fn class_factory_run() -> isize {
    let (input, size) = INPUT.with_borrow(|b| {
        let input = (b.len() <= MAX_JSON)
            .then(|| std::str::from_utf8(b).ok().and_then(Json::parse))
            .flatten();
        (input, b.len())
    });
    let result = match input {
        None => Err("input is not JSON of at most 4 MiB".to_owned()),
        Some(j) if j.get("model").is_some() && size > MAX_MODEL => {
            Err("the model of a class factory is over 1 MiB".to_owned())
        }
        Some(j) => STATE.with_borrow_mut(|state| run(&j, state)),
    };
    match result {
        Ok(bytes) => put(bytes) as isize,
        Err(e) => -(put(e.into_bytes()) as isize),
    }
}
