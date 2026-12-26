//! ChOutputFMU and AddFmuVisualShapes of FMI 2 (crate::fmi_output) for
//! JavaScript: JSON in the input buffer, description rows and values out.

use super::geometry::INPUT;
use crate::fmi3::{Causality, Exporter, Value, Variability, Version};
use crate::fmi_output::{
    write_members, Entry, Member, ShapeArchive, ShapeGeometry, ShapeInstance, ShapeKind,
    VisualItem, VisualShapes,
};
use crate::json::Value as Json;
use crate::math::{Frame, Quat, Vec3};

/// Largest JSON input of [fmi2_output], bytes.
pub const MAX_OUTPUT_INPUT: usize = 1 << 20;

fn put_text(text: String) -> usize {
    let n = text.len();
    INPUT.with(|b| b.replace(text.into_bytes()));
    n
}

fn member(j: &Json) -> Result<Member, String> {
    let value = j.get("value");
    let int = |lo: i64, hi: i64| {
        value
            .and_then(Json::as_f64)
            .filter(|x| x.fract() == 0. && *x >= lo as f64 && *x <= hi as f64)
            .map(|x| x as i64)
            .ok_or_else(|| "member value out of range".to_owned())
    };
    let real = || {
        value
            .and_then(Json::as_f64)
            .ok_or_else(|| "member value is not a number".to_owned())
    };
    Ok(match j.get("type").and_then(Json::as_str).unwrap_or("") {
        "bool" => Member::Bool(
            value
                .and_then(Json::as_bool)
                .ok_or("member value is not a boolean")?,
        ),
        "int" => Member::Int(int(i32::MIN.into(), i32::MAX.into())? as i32),
        "char" => Member::Char(int(i8::MIN.into(), i8::MAX.into())? as i8),
        "unsigned" => Member::Unsigned(int(0, u32::MAX.into())? as u32),
        // Integers above 2^53 do not travel exactly through JSON numbers.
        "unsigned_long" => Member::UnsignedLong(int(0, 1 << 53)? as u64),
        "real" => Member::Real(real()?),
        "float" => Member::Float(real()? as f32),
        "string" => Member::Text(
            value
                .and_then(Json::as_str)
                .ok_or("member value is not a string")?
                .to_owned(),
        ),
        "enum" => Member::Enum,
        "array" => Member::Array(
            value
                .and_then(Json::as_array)
                .ok_or("array value is not a list")?
                .iter()
                .map(member)
                .collect::<Result<_, _>>()?,
        ),
        "object" => Member::Object(entries(value)?),
        "shared" => {
            let id = j.get("id").and_then(Json::as_f64);
            let id = id.filter(|x| x.fract() == 0. && (0.0..=f64::from(u32::MAX)).contains(x));
            Member::Shared(
                id.ok_or("shared id is not an integer")? as u32,
                entries(value)?,
            )
        }
        _ => return Err("unknown member type".into()),
    })
}

fn entries(list: Option<&Json>) -> Result<Vec<Entry>, String> {
    let list = list
        .and_then(Json::as_array)
        .ok_or("entries are not a list")?;
    list.iter()
        .map(|j| {
            let name = j
                .get("name")
                .and_then(Json::as_str)
                .ok_or("entry without a name")?;
            let mut entry = Entry::new(name, member(j)?);
            if let Some(c) = j.get("causality") {
                entry.causality = c
                    .as_str()
                    .and_then(Causality::parse)
                    .ok_or("unknown causality")?;
            }
            if let Some(v) = j.get("variability") {
                entry.variability = v
                    .as_str()
                    .and_then(Variability::parse)
                    .ok_or("unknown variability")?;
            }
            Ok(entry)
        })
        .collect()
}

fn frame(j: Option<&Json>) -> Result<Frame, String> {
    let n: Vec<f64> = j
        .and_then(Json::as_array)
        .map(|a| a.iter().filter_map(Json::as_f64).collect())
        .unwrap_or_default();
    if n.len() != 7 || n.iter().any(|x| !x.is_finite()) {
        return Err("a frame is seven finite numbers: x, y, z, e0, e1, e2, e3".into());
    }
    Ok(Frame {
        position: Vec3::new(n[0], n[1], n[2]),
        rotation: Quat {
            w: n[3],
            x: n[4],
            y: n[5],
            z: n[6],
        },
    })
}

/// `{ visible, mutable, doubleFaced, parameters }` of a shape of class `kind`. The parameters are the archived
/// geometry members in their order: box lengths (3), sphere radius (1), ellipsoid semi-axes (3), cylinder or
/// capsule radius and height (2), barrel Hlow, Hsup, Rvert, Rhor and Roffset (5).
fn archive(kind: ShapeKind, j: &Json) -> Result<ShapeArchive, String> {
    let p: Vec<f64> = j
        .get("parameters")
        .and_then(Json::as_array)
        .ok_or("shape parameters are not a list")?
        .iter()
        .map(|x| x.as_f64().filter(|x| x.is_finite()))
        .collect::<Option<_>>()
        .ok_or("shape parameters are finite numbers")?;
    let count = |n: usize| {
        (p.len() == n)
            .then_some(())
            .ok_or("wrong number of shape parameters")
    };
    let geometry = match kind {
        ShapeKind::Box => count(3).map(|()| ShapeGeometry::Box {
            lengths: Vec3::new(p[0], p[1], p[2]),
        }),
        ShapeKind::Sphere => count(1).map(|()| ShapeGeometry::Sphere { radius: p[0] }),
        ShapeKind::Ellipsoid => count(3).map(|()| ShapeGeometry::Ellipsoid {
            semiaxes: Vec3::new(p[0], p[1], p[2]),
        }),
        ShapeKind::Cylinder => count(2).map(|()| ShapeGeometry::Cylinder {
            radius: p[0],
            height: p[1],
        }),
        ShapeKind::Capsule => count(2).map(|()| ShapeGeometry::Capsule {
            radius: p[0],
            height: p[1],
        }),
        ShapeKind::Barrel => count(5).map(|()| ShapeGeometry::Barrel {
            h_low: p[0],
            h_sup: p[1],
            r_vert: p[2],
            r_hor: p[3],
            r_offset: p[4],
        }),
        _ => {
            Err("only box, sphere, ellipsoid, cylinder, capsule and barrel shapes carry an archive")
        }
    }?;
    let flag = |key: &str, default: bool| match j.get(key) {
        None => Ok(default),
        Some(v) => v.as_bool().ok_or("shape flags are booleans"),
    };
    Ok(ShapeArchive {
        visible: flag("visible", true)?,
        mutable: flag("mutable", false)?,
        double_faced: flag("doubleFaced", false)?,
        geometry,
    })
}

fn identifier(j: &Json) -> Result<i32, String> {
    j.get("identifier")
        .and_then(Json::as_f64)
        .filter(|x| x.fract() == 0. && x.abs() <= f64::from(i32::MAX))
        .map(|x| x as i32)
        .ok_or_else(|| "identifier is not a 32-bit integer".to_owned())
}

fn visual(exporter: &mut Exporter, input: &Json, quirks: bool) -> Result<(), String> {
    let mut items = Vec::new();
    for j in input
        .get("items")
        .and_then(Json::as_array)
        .ok_or("items are not a list")?
    {
        let shapes = match j.get("shapes") {
            None | Some(Json::Null) => None,
            Some(list) => Some(
                list.as_array()
                    .ok_or("shapes are not a list")?
                    .iter()
                    .map(|s| {
                        let class = s
                            .get("class")
                            .and_then(Json::as_str)
                            .ok_or("shape without a class")?;
                        let kind = ShapeKind::of_class(class);
                        Ok(ShapeInstance {
                            kind,
                            frame: frame(s.get("frame"))?,
                            archive: match s.get("archive") {
                                None | Some(Json::Null) => None,
                                Some(a) => Some(archive(kind, a)?),
                            },
                        })
                    })
                    .collect::<Result<Vec<_>, String>>()?,
            ),
        };
        let text = |key| {
            j.get(key)
                .map_or(Some(""), Json::as_str)
                .ok_or("names are strings")
        };
        let item = VisualItem {
            name: text("name")?.to_owned(),
            identifier: identifier(j)?,
            model_frame: frame(j.get("frame"))?,
            shapes,
        };
        items.push((item, text("customName")?.to_owned()));
    }
    let mut shapes = VisualShapes::new();
    shapes.compiled_quirks = quirks;
    let list: Vec<(&VisualItem, &str)> = items.iter().map(|(i, c)| (i, c.as_str())).collect();
    shapes.add(exporter, &list)?;
    for m in input.get("moves").and_then(Json::as_array).unwrap_or(&[]) {
        shapes.update(exporter, identifier(m)?, frame(m.get("frame"))?)?;
    }
    Ok(())
}

/// `kind` 0: ChOutputFMU of `{ entries }`; 1: AddFmuVisualShapes of
/// `{ items, moves }` (`quirks` gives the refusal of the compiled function).
/// A shape `{ class, frame, archive }` with an archive also writes its members.
/// The input buffer holds the JSON (at most [MAX_OUTPUT_INPUT] bytes). The
/// buffer then holds the description rows of an FMI 2 component that starts
/// with `time`, then a `value,name,value` row for each variable; returns the
/// byte count, or minus the length of the error text.
#[no_mangle]
pub extern "C" fn fmi2_output(kind: u32, quirks: bool) -> isize {
    let input = INPUT.with_borrow(|b| {
        (b.len() <= MAX_OUTPUT_INPUT)
            .then(|| std::str::from_utf8(b).ok().and_then(Json::parse))
            .flatten()
    });
    let mut exporter = Exporter::new(Version::Fmi2, "chrono", "chrono", true, false);
    let result = match (kind, input) {
        (_, None) => Err("input is not JSON of at most 1 MiB".to_owned()),
        (0, Some(j)) => {
            entries(j.get("entries")).and_then(|e| write_members(&mut exporter, &e).map(drop))
        }
        (1, Some(j)) => visual(&mut exporter, &j, quirks),
        _ => Err("unknown kind".to_owned()),
    }
    .and_then(|()| exporter.description());
    match result {
        Ok(description) => {
            let mut text = description.rows_text();
            for row in description.rows().iter().filter(|r| r[0] == "var") {
                let value = match exporter.value(&row[2]) {
                    Some(Value::Real(x)) => format!("{x:?}"),
                    Some(Value::Integer(i)) => i.to_string(),
                    Some(Value::Boolean(b)) => u8::from(*b).to_string(),
                    Some(Value::Text(s)) => s.clone(),
                    None => String::new(),
                };
                // The name and the value are quoted as the rows quote text.
                let quote = |s: &str| format!("\"{}\"", s.replace('"', "\"\""));
                text.push_str(&format!("value,{},{}\n", quote(&row[2]), quote(&value)));
            }
            put_text(text) as isize
        }
        Err(e) => -(put_text(e) as isize),
    }
}
