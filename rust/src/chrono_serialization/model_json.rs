// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! A JSON form of the archive [model](super::model), for JavaScript and the replays:
//!
//! ```text
//! { "objects": [ { "type": "4Leaf", "registered": "Leaf", "version": 2, "tag": 7,
//!                  "settableTag": true, "containerName": "leafA",
//!                  "members": [ { "name": "x", "kind": "double", "value": 0.125 } ] } ],
//!   "root": 0 }
//! ```
//!
//! The first `constructorMembers` members (default 0) are the constructor parameters of
//! `ArchiveOutConstructor`. A member is a value with `name` and optional `flags` (the `NVP_*` bits). A value has a
//! `kind`: `bool`, `int`, `double`, `float`, `char`, `unsigned`, `string`,
//! `unsigned_long` and `unsigned_long_long` (`value` a number, or a decimal string for
//! 64-bit values above 2^53), `enum` (`value` and `names`, a list of `[name, id]`),
//! `getset` (`type` one of the scalar kinds), `list` and `fixed` (`type` and `items`, a
//! list of values without names, and optionally `item`, the value that ChArchiveIn reads
//! each item into), `object` (`value` an object index), `shared` and
//! `raw` (`target` an object index or null, `type` the static type, `version` its class
//! version) and `version`
//! (`class` and `version`).

use super::model::{
    Archive, ClassObject, EnumMapper, GetSet, NameValue, Pointer, Value, MAX_VALUES,
};
use crate::json::Value as Json;

/// Largest JSON text of a model, bytes.
pub const MAX_JSON: usize = 4 << 20;

fn int<T: TryFrom<i64>>(j: Option<&Json>, what: &str) -> Result<T, String> {
    j.and_then(Json::as_i64)
        .and_then(|v| T::try_from(v).ok())
        .ok_or_else(|| format!("{what} is not an integer in range"))
}

fn u64_value(j: Option<&Json>) -> Result<u64, String> {
    match j {
        Some(Json::UInt(u)) => Ok(*u),
        Some(Json::Str(s)) if !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit()) => s
            .parse()
            .map_err(|_| "a 64-bit value is out of range".into()),
        other => int(other, "a 64-bit value"),
    }
}

fn text<'a>(j: &'a Json, key: &str) -> Result<&'a str, String> {
    j.get(key)
        .and_then(Json::as_str)
        .ok_or_else(|| format!("{key} is not a string"))
}

fn getset(kind: &str) -> Result<GetSet, String> {
    Ok(match kind {
        "bool" => GetSet::Bool,
        "int" => GetSet::Int,
        "double" => GetSet::Double,
        "float" => GetSet::Float,
        "char" => GetSet::Char,
        "unsigned" => GetSet::Unsigned,
        "string" => GetSet::Text,
        "unsigned_long" => GetSet::UnsignedLong,
        "unsigned_long_long" => GetSet::UnsignedLongLong,
        _ => return Err("unknown getter and setter type".into()),
    })
}

/// One value of the JSON form; `budget` counts down the values read.
pub fn value_from_json(j: &Json, budget: &mut usize) -> Result<Value, String> {
    *budget = budget
        .checked_sub(1)
        .ok_or("the model holds too many values")?;
    let v = j.get("value");
    let pointer = || -> Result<Pointer, String> {
        let static_type = text(j, "type")?;
        let version = match j.get("version") {
            None => 0,
            v => int(v, "a pointer class version")?,
        };
        Ok(match j.get("target") {
            None | Some(Json::Null) => Pointer::null(static_type),
            t => Pointer::to(int(t, "a pointer target")?, static_type),
        }
        .with_version(version))
    };
    Ok(match text(j, "kind")? {
        "bool" => Value::Bool(
            v.and_then(Json::as_bool)
                .ok_or("a bool value is not a boolean")?,
        ),
        "int" => Value::Int(int(v, "an int value")?),
        "double" => Value::Double(
            v.and_then(Json::as_f64)
                .ok_or("a double value is not a number")?,
        ),
        "float" => Value::Float(
            v.and_then(Json::as_f64)
                .ok_or("a float value is not a number")? as f32,
        ),
        "char" => Value::Char(int(v, "a char value")?),
        "unsigned" => Value::Unsigned(int(v, "an unsigned value")?),
        "string" => Value::Text(
            v.and_then(Json::as_str)
                .ok_or("a string value is not a string")?
                .to_owned(),
        ),
        "unsigned_long" => Value::UnsignedLong(u64_value(v)?),
        "unsigned_long_long" => Value::UnsignedLongLong(u64_value(v)?),
        "enum" => {
            let mut mapper = EnumMapper::new(int(v, "an enum value")?);
            for pair in j
                .get("names")
                .and_then(Json::as_array)
                .ok_or("enum names are not a list")?
            {
                let entry = pair
                    .as_array()
                    .filter(|p| p.len() == 2)
                    .ok_or("an enum name is not [name, id]")?;
                let name = entry[0].as_str().ok_or("an enum name is not a string")?;
                *budget = budget
                    .checked_sub(1)
                    .ok_or("the model holds too many values")?;
                mapper.add_mapping(name, int(Some(&entry[1]), "an enum id")?);
            }
            Value::Enum(mapper)
        }
        "getset" => Value::GetSet(getset(text(j, "type")?)?),
        kind @ ("list" | "fixed") => {
            let items = j
                .get("items")
                .and_then(Json::as_array)
                .ok_or("container items are not a list")?
                .iter()
                .map(|x| value_from_json(x, budget))
                .collect::<Result<Vec<_>, _>>()?;
            let mut container = if kind == "list" {
                Value::list(text(j, "type")?, items)
            } else {
                Value::fixed_array(text(j, "type")?, items)
            };
            if let (Some(item), Value::Container(c)) = (j.get("item"), &mut container) {
                c.item = Some(Box::new(value_from_json(item, budget)?));
            }
            container
        }
        "object" => Value::Object(int(v, "an object index")?),
        "shared" => Value::Shared(pointer()?),
        "raw" => Value::Raw(pointer()?),
        "version" => Value::Version(
            text(j, "class")?.to_owned(),
            int(j.get("version"), "a version")?,
        ),
        _ => return Err("unknown value kind".into()),
    })
}

/// A member of the JSON form: a value with its name and flags.
pub fn member_from_json(j: &Json, budget: &mut usize) -> Result<NameValue, String> {
    let mut member = NameValue::new(text(j, "name")?, value_from_json(j, budget)?);
    if let Some(f) = j.get("flags") {
        member.flags = int::<u8>(Some(f), "flags").and_then(|f| {
            if f < 8 {
                Ok(f)
            } else {
                Err("unknown flags".into())
            }
        })?;
    }
    Ok(member)
}

/// The model and the index of the root object of a JSON text of at most [MAX_JSON]
/// bytes with at most [MAX_VALUES] values.
pub fn archive_from_json(text_in: &str) -> Result<(Archive, usize), String> {
    if text_in.len() > MAX_JSON {
        return Err("the model text is over 4 MiB".into());
    }
    archive_from_value(&Json::parse(text_in).ok_or("the model is not JSON")?)
}

/// The model and the index of the root object of a parsed JSON form.
pub fn archive_from_value(j: &Json) -> Result<(Archive, usize), String> {
    let mut budget = MAX_VALUES;
    let mut archive = Archive::default();
    for o in j
        .get("objects")
        .and_then(Json::as_array)
        .ok_or("objects are not a list")?
    {
        budget = budget
            .checked_sub(1)
            .ok_or("the model holds too many values")?;
        let mut object = ClassObject::new(text(o, "type")?, Vec::new());
        object.registered = match o.get("registered") {
            None | Some(Json::Null) => None,
            Some(r) => Some(r.as_str().ok_or("registered is not a string")?.to_owned()),
        };
        if let Some(v) = o.get("version") {
            object.version = int(Some(v), "a class version")?;
        }
        object.tag = match o.get("tag") {
            None | Some(Json::Null) => None,
            t => Some(int(t, "a tag")?),
        };
        object.settable_tag = match o.get("settableTag") {
            None => false,
            Some(b) => b.as_bool().ok_or("settableTag is not a boolean")?,
        };
        object.container_name = match o.get("containerName") {
            None | Some(Json::Null) => None,
            Some(n) => Some(
                n.as_str()
                    .ok_or("containerName is not a string")?
                    .to_owned(),
            ),
        };
        for m in o
            .get("members")
            .and_then(Json::as_array)
            .ok_or("members are not a list")?
        {
            object.members.push(member_from_json(m, &mut budget)?);
        }
        if let Some(n) = o.get("constructorMembers") {
            object.constructor_members = int::<usize>(Some(n), "constructorMembers")?;
        }
        archive.objects.push(object);
    }
    let root = int::<usize>(j.get("root"), "root")?;
    if root >= archive.objects.len() {
        return Err("the root object does not exist".into());
    }
    archive.validate()?;
    Ok((archive, root))
}
