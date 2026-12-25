//! ChParserURDF for JavaScript: one parser per Wasm instance. Text goes both ways through the INPUT buffer. A function
//! that can refuse returns the length of its text or 0, or the negative length of the error text.
use super::{error, INPUT};
use crate::{
    json::Value,
    math::Frame,
    urdf::{ActuationType, Model, Parser, Shape},
};
use std::{cell::RefCell, fmt::Write};

thread_local! {
    static PARSER: RefCell<Option<Parser>> = const { RefCell::new(None) };
}

type Result<T> = std::result::Result<T, String>;

fn with<T>(run: impl FnOnce(&mut Parser) -> Result<T>) -> Result<T> {
    PARSER.with_borrow_mut(|slot| run(slot.as_mut().ok_or("missing parser")?))
}

fn input<T>(read: impl FnOnce(&str) -> Result<T>) -> Result<T> {
    INPUT.with_borrow(|bytes| read(std::str::from_utf8(bytes).map_err(|_| "invalid UTF-8")?))
}

fn text(result: Result<String>) -> i32 {
    match result {
        Ok(text) => {
            let size = text.len();
            INPUT.with(|slot| slot.replace(text.into_bytes()));
            i32::try_from(size).unwrap_or(0)
        }
        Err(e) => error(e),
    }
}

fn done(result: Result<()>) -> i32 {
    result.map_or_else(error, |()| 0)
}

fn quote(out: &mut String, text: &str) {
    Value::Str(text.to_owned()).write(out);
}

/// A JSON array; the exponent form keeps a huge number short.
fn numbers(out: &mut String, values: impl IntoIterator<Item = f64>) {
    out.push('[');
    for (i, v) in values.into_iter().enumerate() {
        let comma = if i == 0 { "" } else { "," };
        let _ = write!(out, "{comma}{v:e}");
    }
    out.push(']');
}

fn pose(f: Frame) -> [f64; 7] {
    let (p, q) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn list<T>(out: &mut String, items: impl IntoIterator<Item = T>, f: impl Fn(&mut String, T)) {
    out.push('[');
    for (i, item) in items.into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        f(out, item);
    }
    out.push(']');
}

fn optional(out: &mut String, value: Option<f64>) {
    match value {
        Some(v) => {
            let _ = write!(out, "{v:e}");
        }
        None => out.push_str("null"),
    }
}

/// `[kind, pose, dimensions, file]`.
fn shape(out: &mut String, origin: Frame, shape: &Shape) {
    let (kind, dims, file) = match shape {
        Shape::Sphere { radius } => (0, vec![*radius], ""),
        Shape::Box { size } => (1, vec![size.x, size.y, size.z], ""),
        Shape::Cylinder { radius, length } => (2, vec![*radius, *length], ""),
        Shape::Mesh {
            filename, scale, ..
        } => (3, vec![scale.x, scale.y, scale.z], filename.as_str()),
        Shape::Unsupported => (-1, Vec::new(), ""),
    };
    let _ = write!(out, "[{kind},");
    numbers(out, pose(origin));
    out.push(',');
    numbers(out, dims);
    out.push(',');
    quote(out, file);
    out.push(']');
}

/// GetModelTree as JSON, links and joints in the order of their names; `urdfModelTree` of chrono.mjs names the fields.
fn tree(m: &Model) -> String {
    let mut out = String::from("{\"name\":");
    quote(&mut out, &m.name);
    out.push_str(",\"root\":");
    quote(&mut out, &m.links[m.root].name);
    out.push_str(",\"materials\":");
    list(&mut out, &m.materials, |out, x| {
        out.push('[');
        quote(out, &x.name);
        out.push(',');
        numbers(out, x.color.map(f64::from));
        out.push(',');
        quote(out, &x.texture);
        out.push(']');
    });
    out.push_str(",\"links\":");
    list(&mut out, m.links_by_name(), |out, l| {
        out.push('[');
        quote(out, &l.name);
        out.push(',');
        match l.inertial {
            Some(i) => {
                let entries = i.inertia.into_iter().flatten();
                numbers(
                    out,
                    [i.mass].into_iter().chain(pose(i.origin)).chain(entries),
                );
            }
            None => out.push_str("null"),
        }
        out.push(',');
        list(out, &l.visuals, |out, v| {
            out.push('[');
            shape(out, v.origin, &v.shape);
            let _ = write!(out, ",{}]", v.material.map_or(-1, |i| i as i64));
        });
        out.push(',');
        list(out, &l.collisions, |out, c| shape(out, c.origin, &c.shape));
        let _ = write!(out, ",{}]", u8::from(l.is_discarded()));
    });
    out.push_str(",\"joints\":");
    list(&mut out, m.joints_by_name(), |out, j| {
        out.push('[');
        for text in [&j.name, j.kind.name(), &m.links[j.parent].name] {
            quote(out, text);
            out.push(',');
        }
        quote(out, &m.links[j.child].name);
        out.push(',');
        numbers(out, pose(j.origin));
        out.push(',');
        numbers(out, [j.axis.x, j.axis.y, j.axis.z]);
        // A record is an array of its values, an omitted value or record null.
        for record in [
            j.limits
                .map(|l| vec![Some(l.range()[0]), Some(l.range()[1]), l.effort, l.velocity]),
            j.safety.map(|s| {
                let gains = [s.k_position, s.k_velocity];
                let limits = [s.soft_lower_limit, s.soft_upper_limit];
                limits.into_iter().chain(gains).map(Some).collect()
            }),
            j.calibration.map(|c| vec![c.rising, c.falling]),
            j.dynamics
                .map(|d| [d.damping, d.friction].map(|v| v.or(Some(0.))).to_vec()),
        ] {
            out.push(',');
            match record {
                Some(values) => list(out, values, optional),
                None => out.push_str("null"),
            }
        }
        out.push(',');
        match &j.mimic {
            Some(x) => {
                out.push('[');
                quote(out, &x.joint);
                let _ = write!(out, ",{:e},{:e}]", x.multiplier, x.offset);
            }
            None => out.push_str("null"),
        }
        out.push(']');
    });
    out.push('}');
    out
}

/// Make the parser of this instance from INPUT: a file name of `name` bytes, then the URDF text. The text of the result
/// is the model tree as JSON. A refused text leaves the present parser.
#[no_mangle]
pub extern "C" fn urdf_parser_new(name: usize) -> i32 {
    let made = input(|text| {
        let parts = text.split_at_checked(name).ok_or("invalid file name")?;
        Parser::new(parts.0, parts.1)
    });
    text(made.map(|parser| {
        let text = tree(parser.model());
        PARSER.set(Some(parser));
        text
    }))
}

/// A text of the parser: 0 GetXMLstring, 1 PrintModelBodyTree, 2 PrintModelBodies, 3 PrintModelJoints.
#[no_mangle]
pub extern "C" fn urdf_parser_print(kind: i32) -> i32 {
    text(with(|p| {
        Ok(match kind {
            0 => p.xml_string().to_owned(),
            1 => p.print_model_body_tree(),
            2 => p.print_model_bodies(),
            3 => p.print_model_joints(),
            _ => return Err("unknown text".into()),
        })
    }))
}

/// SetJointActuationType of the joint named in INPUT, or SetAllJointsActuationType for `all`. `kind` is 0 position, 1
/// speed or 2 force.
#[no_mangle]
pub extern "C" fn urdf_parser_actuate(kind: i32, all: bool) -> i32 {
    let kind = match kind {
        0 => ActuationType::Position,
        1 => ActuationType::Speed,
        2 => ActuationType::Force,
        _ => return error("unknown actuation type".into()),
    };
    done(with(|p| {
        if all {
            p.set_all_joints_actuation_type(kind)
        } else {
            input(|name| p.set_joint_actuation_type(name, kind))
        }
    }))
}
