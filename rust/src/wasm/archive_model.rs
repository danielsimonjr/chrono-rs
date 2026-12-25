//! The generic archive of chrono/serialization (crate::chrono_serialization::model) for
//! JavaScript: ChArchiveOutASCII, ChObjectExplorer, ChArchivePointerMap,
//! ChArchiveSetUniqueTags, ChArchiveOutJSON, ChArchiveOutBinary, ChArchiveInJSON,
//! ChArchiveInXML and ChArchiveInBinary over the JSON form of a model.

use super::geometry::INPUT;
use crate::chrono_serialization::archive_in::ArchiveIn;
use crate::chrono_serialization::ascii::ArchiveOutAscii;
use crate::chrono_serialization::binary::LongWidth;
use crate::chrono_serialization::binary_out::ArchiveOutBinary;
use crate::chrono_serialization::explorer::{Found, ObjectExplorer};
use crate::chrono_serialization::json_out::ArchiveOutJson;
use crate::chrono_serialization::model::{Archive, ArchiveOut, NameValue, Value};
use crate::chrono_serialization::model_json::{archive_from_value, value_from_json, MAX_JSON};
use crate::chrono_serialization::utils::{PointerMap, SetUniqueTags};
use crate::json::Value as Json;

pub(super) fn put(bytes: Vec<u8>) -> usize {
    let n = bytes.len();
    INPUT.with(|b| b.replace(bytes));
    n
}

/// The width of `unsigned long` in a binary archive: `longBytes`, 8 (Linux and macOS,
/// the default) or 4 (Windows).
pub(super) fn long_width(options: &Json, key: &str) -> Result<LongWidth, String> {
    match options.get(key).map(Json::as_i64) {
        None | Some(Some(8)) => Ok(LongWidth::Lp64),
        Some(Some(4)) => Ok(LongWidth::Llp64),
        _ => Err(format!("{key} is 4 or 8")),
    }
}

pub(super) fn from_hex(text: &str) -> Option<Vec<u8>> {
    let digit = |c: u8| char::from(c).to_digit(16);
    let (pairs, rest) = text.as_bytes().as_chunks::<2>();
    if !rest.is_empty() {
        return None;
    }
    pairs
        .iter()
        .map(|p| Some((digit(p[0])? * 16 + digit(p[1])?) as u8))
        .collect()
}

pub(super) fn flag(options: &Json, key: &str, default: bool) -> Result<bool, String> {
    match options.get(key) {
        None => Ok(default),
        Some(v) => v.as_bool().ok_or_else(|| format!("{key} is not a boolean")),
    }
}

fn indices(options: &Json, key: &str, objects: usize) -> Result<Vec<usize>, String> {
    let Some(list) = options.get(key) else {
        return Ok(Vec::new());
    };
    list.as_array()
        .ok_or_else(|| format!("{key} is not a list"))?
        .iter()
        .map(|v| {
            v.as_i64()
                .and_then(|i| usize::try_from(i).ok())
                .filter(|i| *i < objects)
                .ok_or_else(|| format!("{key} names a missing object"))
        })
        .collect()
}

/// The settings of ChArchive and ChArchiveOut from the options.
fn settings(archive: &mut ArchiveOut, options: &Json, objects: usize) -> Result<(), String> {
    archive.use_versions = flag(options, "useVersions", archive.use_versions)?;
    archive.cluster_class_versions = flag(options, "clusterClassVersions", true)?;
    archive.cut_all_pointers = flag(options, "cutAllPointers", false)?;
    archive.cut_shallow_pointers = flag(options, "cutShallowPointers", false)?;
    archive.empty_shallow_containers = flag(options, "emptyShallowContainers", false)?;
    archive.use_gettag_as_id = flag(options, "useGetTagAsId", false)?;
    archive.compiled_quirks = flag(options, "compiledQuirks", false)?;
    archive.cut_pointers = indices(options, "cutPointers", objects)?
        .into_iter()
        .collect();
    if let Some(list) = options.get("externalPointers") {
        for pair in list.as_array().ok_or("externalPointers is not a list")? {
            let p = pair
                .as_array()
                .filter(|p| p.len() == 2)
                .ok_or("an external pointer is not [object, id]")?;
            let object = p[0]
                .as_i64()
                .and_then(|i| usize::try_from(i).ok())
                .filter(|i| *i < objects);
            let id = p[1].as_i64().and_then(|i| usize::try_from(i).ok());
            match (object, id) {
                (Some(o), Some(id)) => archive.unbind_external_pointer(o, id),
                _ => {
                    return Err(
                        "an external pointer names a missing object or a negative ID".into(),
                    )
                }
            }
        }
    }
    archive.external_tags = indices(options, "externalTags", usize::MAX)?
        .into_iter()
        .collect();
    Ok(())
}

fn found_json(found: &[Found]) -> String {
    let items: Vec<Json> = found
        .iter()
        .map(|f| {
            let value = match &f.value {
                Value::Bool(b) => Json::Bool(*b),
                Value::Int(i) => Json::Int((*i).into()),
                Value::Double(x) => Json::Float(*x),
                Value::Float(x) => Json::Float(f64::from(*x)),
                Value::Char(c) => Json::Int((*c).into()),
                Value::Unsigned(u) => Json::Int((*u).into()),
                Value::UnsignedLong(u) | Value::UnsignedLongLong(u) => Json::Str(u.to_string()),
                Value::Text(s) => Json::Str(s.clone()),
                Value::Object(i) => Json::object(vec![("object", Json::Int(*i as i64))]),
                _ => Json::Null,
            };
            Json::object(vec![
                ("name", Json::Str(f.name.clone())),
                ("type", Json::Str(f.type_name.clone())),
                ("isArray", Json::Bool(f.is_array())),
                ("isClass", Json::Bool(f.is_class())),
                ("isPointer", Json::Bool(f.is_pointer())),
                ("value", value),
            ])
        })
        .collect();
    Json::Array(items).to_text()
}

/// Result bytes of the writers; the other kinds are text.
fn run_bytes(kind: u32, input: &Json) -> Result<Vec<u8>, String> {
    match kind {
        5 | 6 => write(kind, input),
        _ => run(kind, input).map(String::into_bytes),
    }
}

/// `ChArchiveOutJSON` (5) or `ChArchiveOutBinary` (6) of the root.
fn write(kind: u32, input: &Json) -> Result<Vec<u8>, String> {
    let (archive, root_value, options) = parts(input)?;
    let n = archive.objects.len();
    if kind == 5 {
        let mut out = ArchiveOutJson::new(flag(&options, "fullPrecision", true)?);
        settings(&mut out.archive, &options, n)?;
        out.compiled_quirks = out.archive.compiled_quirks;
        out.write(&archive, &root_value)?;
        Ok(out.finish().into_bytes())
    } else {
        let mut out = ArchiveOutBinary::new(long_width(&options, "longBytes")?);
        settings(&mut out.archive, &options, n)?;
        out.compiled_quirks = out.archive.compiled_quirks;
        out.write(&archive, &root_value)?;
        Ok(out.bytes().to_vec())
    }
}

/// The model, its root as a name-value pair and the options of an input.
fn parts(input: &Json) -> Result<(Archive, NameValue, Json), String> {
    let model = input.get("model").ok_or("no model")?;
    let (archive, root) = archive_from_value(model)?;
    let options = input
        .get("options")
        .cloned()
        .unwrap_or(Json::Object(Vec::new()));
    let name = options
        .get("rootName")
        .and_then(Json::as_str)
        .unwrap_or("root");
    let root = NameValue::new(name, Value::Object(root));
    Ok((archive, root, options))
}

fn run(kind: u32, input: &Json) -> Result<String, String> {
    let (mut archive, root_value, options) = parts(input)?;
    let Value::Object(root) = root_value.value else {
        return Err("the root is not an object".into());
    };
    let n = archive.objects.len();
    match kind {
        0 => {
            let mut out = ArchiveOutAscii::new();
            settings(&mut out.archive, &options, n)?;
            out.set_suppress_names(flag(&options, "suppressNames", false)?);
            out.write(&archive, &root_value)?;
            Ok(out.text().to_owned())
        }
        1 => {
            let mut ex = ObjectExplorer::new();
            ex.set_use_wildcards(flag(&options, "useWildcards", true)?);
            ex.set_use_user_names(flag(&options, "useUserNames", true)?);
            ex.compiled_quirks = flag(&options, "compiledQuirks", false)?;
            let path = options
                .get("path")
                .and_then(Json::as_str)
                .ok_or("path is not a string")?;
            match options
                .get("mode")
                .and_then(Json::as_str)
                .unwrap_or("values")
            {
                "value" => Ok(ex
                    .fetch_double(&archive, root, path)?
                    .map_or(Json::Null, Json::Float)
                    .to_text()),
                "values" => Ok(found_json(ex.fetch_values(&archive, root, path)?)),
                "isObject" => {
                    let mut budget = 1 << 16;
                    let value = match options.get("value") {
                        None => Value::Object(root),
                        Some(v) => value_from_json(v, &mut budget)?,
                    };
                    Ok(Json::Bool(ex.is_object(&archive, &value)?).to_text())
                }
                _ => Err("mode is value, values or isObject".into()),
            }
        }
        2 => {
            let mut map = PointerMap::new();
            map.process_objects_byval = flag(&options, "processObjectsByValue", false)?;
            map.process_objects_byref = flag(&options, "processObjectsByReference", true)?;
            map.build_map_id_ptr = flag(&options, "buildMapIdPtr", true)?;
            map.build_map_ptr_id = flag(&options, "buildMapPtrId", true)?;
            map.write(&archive, &root_value)?;
            let mut ids: Vec<(usize, usize)> = map.id_to_object.into_iter().collect();
            ids.sort_unstable();
            let mut shared: Vec<(usize, String)> = map.shared.into_iter().collect();
            shared.sort_unstable();
            let pairs = |v: Vec<(usize, usize)>| {
                Json::Array(
                    v.into_iter()
                        .map(|(a, b)| Json::Array(vec![Json::Int(a as i64), Json::Int(b as i64)]))
                        .collect(),
                )
            };
            let mut objects: Vec<(usize, usize)> = map.object_to_id.into_iter().collect();
            objects.sort_unstable();
            Ok(Json::object(vec![
                ("idToObject", pairs(ids)),
                ("objectToId", pairs(objects)),
                (
                    "shared",
                    Json::Array(
                        shared
                            .into_iter()
                            .map(|(i, name)| {
                                Json::Array(vec![Json::Int(i as i64), Json::Str(name)])
                            })
                            .collect(),
                    ),
                ),
            ])
            .to_text())
        }
        3 => {
            let start = match options.get("startingId") {
                None => 1,
                Some(v) => v
                    .as_i64()
                    .and_then(|v| i32::try_from(v).ok())
                    .ok_or("startingId is not an int")?,
            };
            let mut tags = SetUniqueTags::new(start);
            tags.skip_already_tagged = flag(&options, "skipAlreadyTagged", true)?;
            tags.process_objects_byval = flag(&options, "processObjectsByValue", true)?;
            tags.process_objects_byref = flag(&options, "processObjectsByReference", true)?;
            tags.compiled_quirks = flag(&options, "compiledQuirks", false)?;
            tags.write(&mut archive, &root_value)?;
            let list = archive
                .objects
                .iter()
                .map(|o| o.tag.map_or(Json::Null, |t| Json::Int(t.into())))
                .collect();
            Ok(Json::object(vec![
                ("tags", Json::Array(list)),
                ("next", Json::Int(tags.current_id.into())),
            ])
            .to_text())
        }
        4 => {
            let xml = flag(&options, "xml", false)?;
            let bytes = options.get("bytes");
            let mut reader = if bytes.is_some() || flag(&options, "binary", false)? {
                ArchiveIn::binary()
            } else if xml {
                ArchiveIn::xml()
            } else {
                ArchiveIn::json()
            };
            reader.set_templates(&archive, &indices(&options, "templates", n)?)?;
            let tolerate = reader.try_tolerate_missing_tokens(flag(&options, "tolerate", false)?);
            reader.use_versions = flag(&options, "useVersions", true)?;
            reader.cluster_class_versions = flag(&options, "clusterClassVersions", true)?;
            reader.set_on_external_conflict_rebind(flag(&options, "rebindOnConflict", true)?);
            if let Some(list) = options.get("externals") {
                for pair in list.as_array().ok_or("externals is not a list")? {
                    let p = pair
                        .as_array()
                        .filter(|p| p.len() == 2)
                        .ok_or("an external is not [id, object]")?;
                    let id = match &p[0] {
                        Json::Int(i) => u64::try_from(*i).ok(),
                        Json::UInt(u) => Some(*u),
                        _ => None,
                    };
                    let object = p[1]
                        .as_i64()
                        .and_then(|i| usize::try_from(i).ok())
                        .filter(|i| *i < n);
                    match (id, object) {
                        (Some(id), Some(o)) => reader.rebind_external_shared(o, id, ""),
                        _ => {
                            return Err("an external names a negative ID or a missing object".into())
                        }
                    }
                }
            }
            let document = bytes
                .or(options.get("document"))
                .and_then(Json::as_str)
                .ok_or("document is not a string")?;
            let mut value = root_value;
            let read = if bytes.is_some() {
                let stream = from_hex(document).ok_or("bytes are not hexadecimal")?;
                let long = long_width(&options, "longBytes")?;
                let used = reader.read_binary(&mut archive, &mut value, &stream, long)?;
                if used != stream.len() {
                    return Err(format!("{} bytes follow the value", stream.len() - used));
                }
                true
            } else if xml {
                reader.read_xml(&mut archive, &mut value, document)?
            } else {
                reader.read_json(&mut archive, &mut value, document)?
            };
            let mut out = ArchiveOutAscii::new();
            out.write(&archive, &value)?;
            let mut versions: Vec<(&String, &Option<i32>)> =
                reader.class_versions().iter().collect();
            versions.sort_unstable();
            Ok(Json::object(vec![
                ("read", Json::Bool(read)),
                ("ascii", Json::Str(out.text().to_owned())),
                (
                    "canTolerate",
                    Json::Bool(reader.can_tolerate_missing_tokens()),
                ),
                ("tolerate", Json::Bool(tolerate)),
                (
                    "counter",
                    Json::Int(reader.counter_external_conflict_rebind().into()),
                ),
                (
                    "versions",
                    Json::Array(
                        versions
                            .into_iter()
                            .map(|(c, v)| {
                                Json::Array(vec![
                                    Json::Str(c.clone()),
                                    v.map_or(Json::Null, |v| Json::Int(v.into())),
                                ])
                            })
                            .collect(),
                    ),
                ),
            ])
            .to_text())
        }
        _ => Err("unknown kind".into()),
    }
}

/// `kind` 0: ChArchiveOutASCII text; 1: ChObjectExplorer results; 2: ChArchivePointerMap;
/// 3: ChArchiveSetUniqueTags; 4: ChArchiveInJSON, or ChArchiveInXML with
/// `options.xml`, or ChArchiveInBinary with `options.bytes` (hexadecimal), reads
/// `options.document` into the model and returns the ChArchiveOutASCII text of the root
/// with the reader state; 5: ChArchiveOutJSON text; 6: ChArchiveOutBinary stream. The input buffer holds
/// `{ model, options }` as JSON (at most 4 MiB, see model_json for the model). The buffer then holds the text or JSON result;
/// returns its byte count, or minus the length of the error text. The archive model
/// holds at most MAX_VALUES values and a text or stream at most 8 MiB, which keep one call
/// below 96 MiB of Wasm memory.
#[no_mangle]
pub extern "C" fn archive_model_run(kind: u32) -> isize {
    let input = INPUT.with_borrow(|b| {
        (b.len() <= MAX_JSON)
            .then(|| std::str::from_utf8(b).ok().and_then(Json::parse))
            .flatten()
    });
    let result = match input {
        None => Err("input is not JSON of at most 4 MiB".to_owned()),
        Some(j) => run_bytes(kind, &j),
    };
    match result {
        Ok(bytes) => put(bytes) as isize,
        Err(e) => -(put(e.into_bytes()) as isize),
    }
}
